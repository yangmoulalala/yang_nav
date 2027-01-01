#include "sentry_nav_core/nav_node.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <rclcpp_components/register_node_macro.hpp>
#include <sstream>

namespace sentry_nav_core {

namespace {
bool extractJsonDouble(const std::string& js, const std::string& key, double& val) {
  const std::string pat = "\"" + key + "\"";
  auto pos = js.find(pat);
  if (pos == std::string::npos) return false;
  pos = js.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  try {
    val = std::stod(js.substr(pos + 1));
    return std::isfinite(val);
  } catch (...) {
    return false;
  }
}

bool extractJsonBool(const std::string& js, const std::string& key, bool& val) {
  const std::string pat = "\"" + key + "\"";
  auto pos = js.find(pat);
  if (pos == std::string::npos) return false;
  pos = js.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  auto sub = js.substr(pos + 1, 12);
  if (sub.find("true") != std::string::npos) { val = true; return true; }
  if (sub.find("false") != std::string::npos) { val = false; return true; }
  return false;
}

bool extractJsonString(const std::string& js, const std::string& key, std::string& val) {
  const std::string pat = "\"" + key + "\"";
  auto pos = js.find(pat);
  if (pos == std::string::npos) return false;
  pos = js.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  auto q1 = js.find('"', pos + 1);
  if (q1 == std::string::npos) return false;
  auto q2 = js.find('"', q1 + 1);
  if (q2 == std::string::npos) return false;
  val = js.substr(q1 + 1, q2 - q1 - 1);
  return true;
}

Eigen::Isometry3d isoFromTf(const geometry_msgs::msg::TransformStamped& tf) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y,
                                    tf.transform.translation.z);
  Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                       tf.transform.rotation.y, tf.transform.rotation.z);
  if (q.norm() > 1e-6) T.linear() = q.normalized().toRotationMatrix();
  return T;
}
}  // namespace

void AsyncBlackboxWriter::start(const std::string& jsonl_path, double fsync_period_s) {
  if (jsonl_path.empty() || running_.exchange(true)) return;
  path_ = jsonl_path;
  fsync_period_s_ = std::max(0.2, fsync_period_s);
  thread_ = std::thread([this] { loop(); });
}

void AsyncBlackboxWriter::stop() {
  if (!running_.exchange(false)) return;
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

void AsyncBlackboxWriter::enqueue(std::string line) {
  if (!running_.load()) return;
  std::lock_guard<std::mutex> lk(mtx_);
  if (queue_.size() >= kMaxQueue) {
    queue_.pop_front();  // Bounded non-blocking drop: NEVER stalls 50Hz control!
  }
  queue_.push_back(std::move(line));
  cv_.notify_one();
}

void AsyncBlackboxWriter::loop() {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path p(path_);
  if (p.has_parent_path()) fs::create_directories(p.parent_path(), ec);

  int fd = ::open(path_.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (fd < 0) return;

  auto last_sync = std::chrono::steady_clock::now();
  bool dirty = false;

  while (running_.load()) {
    std::deque<std::string> batch;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      cv_.wait_for(lk, std::chrono::milliseconds(100),
                   [this] { return !queue_.empty() || !running_.load(); });
      batch.swap(queue_);
    }
    for (const auto& line : batch) {
      std::string row = line + "\n";
      ssize_t ignored = ::write(fd, row.data(), row.size());
      (void)ignored;
      dirty = true;
    }
    const auto now = std::chrono::steady_clock::now();
    if (dirty && std::chrono::duration<double>(now - last_sync).count() >= fsync_period_s_) {
      ::fdatasync(fd);
      last_sync = now;
      dirty = false;
    }
  }
  if (dirty) ::fdatasync(fd);
  ::close(fd);
}

NavNode::NavNode(const rclcpp::NodeOptions& options) : Node("sentry_nav_core", options) {
  config_path_ = declare_parameter<std::string>("navigation_config", "config/navigation.yaml");
  const std::string& cfg_path = config_path_;
  const std::string session_dir = declare_parameter<std::string>("session_dir", "logs/latest");
  const std::string terrain_override = declare_parameter<std::string>("terrain_bin", "");
  const bool default_lock = declare_parameter<bool>("default_control_locked", false);
  emergency_locked_ = default_lock;

  std::string err;
  if (!engine_.loadConfigYaml(cfg_path, &err)) {
    RCLCPP_WARN(get_logger(), "Nav config load warning: %s", err.c_str());
  }
  const double yaml_odom_timeout =
      (std::isfinite(engine_.config().odom_timeout_s) && engine_.config().odom_timeout_s > 0.0f)
          ? static_cast<double>(engine_.config().odom_timeout_s)
          : 0.50;
  odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", yaml_odom_timeout);
  if (!std::isfinite(odom_timeout_s_) || odom_timeout_s_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "Invalid odom_timeout_s=%.3f; clamping to %.3fs",
                odom_timeout_s_, yaml_odom_timeout);
    odom_timeout_s_ = yaml_odom_timeout;
  }
  const double yaml_fold_timeout =
      (std::isfinite(engine_.config().fold_state_timeout_s) && engine_.config().fold_state_timeout_s > 0.0f)
          ? static_cast<double>(engine_.config().fold_state_timeout_s)
          : 0.50;
  fold_state_timeout_s_ = declare_parameter<double>("fold_state_timeout_s", yaml_fold_timeout);
  if (!std::isfinite(fold_state_timeout_s_) || fold_state_timeout_s_ <= 0.0) {
    fold_state_timeout_s_ = yaml_fold_timeout;
  }

  std::string terrain_path = terrain_override;
  if (terrain_path.empty() && std::filesystem::exists(cfg_path)) {
    try {
      const YAML::Node root = YAML::LoadFile(cfg_path);
      if (const auto ar = root["arena"]; ar && ar["terrain_file"]) {
        std::filesystem::path tf(ar["terrain_file"].as<std::string>());
        if (tf.extension() == ".msgpack") tf.replace_extension(".bin");
        if (tf.is_relative()) {
          const auto ws_root = std::filesystem::absolute(cfg_path).parent_path().parent_path();
          if (std::filesystem::exists(ws_root / tf)) tf = ws_root / tf;
        }
        terrain_path = tf.string();
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Failed parsing terrain_file from %s: %s", cfg_path.c_str(), e.what());
    }
  }
  if (!terrain_path.empty() && std::filesystem::exists(terrain_path)) {
    if (engine_.loadTerrainBin(terrain_path, &err)) {
      loaded_terrain_path_ = terrain_path;
      const auto& tg = engine_.terrain();
      RCLCPP_INFO(get_logger(),
                  "Loaded 2.5D terrain.bin: %s (%dx%d @ %.3fm, origin=[%.3f, %.3f], span=[%.2f, %.2f])",
                  terrain_path.c_str(), tg.width(), tg.height(), tg.resolution(),
                  tg.originX(), tg.originY(),
                  tg.originX() + tg.width() * tg.resolution(),
                  tg.originY() + tg.height() * tg.resolution());
    } else {
      RCLCPP_WARN(get_logger(), "Failed loading terrain.bin %s: %s", terrain_path.c_str(), err.c_str());
    }
  }

  blackbox_.start((std::filesystem::path(session_dir) / "flight.jsonl").string(), 1.0);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  // Attach TransformListener to this node (intra-process TF in component_container_mt, zero extra node/socket!).
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

  control_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cloud_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions cloud_opts;
  cloud_opts.callback_group = cloud_cb_group_;

  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 20, [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdom(m); });
  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar/points", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onCloud(m); }, cloud_opts);
  yaw_enc_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/chassis/big_yaw", 50, [this](const std_msgs::msg::Float32::ConstSharedPtr m) { onYawEnc(m); });
  fold_state_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "/chassis/fold_state", 50, [this](const std_msgs::msg::UInt8::ConstSharedPtr m) { onFoldState(m); });
  goal_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/chassis/goal_valid", 20, [this](const std_msgs::msg::Bool::ConstSharedPtr m) { onGoalValid(m); });
  goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/nav/goal_xy", 10, [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr m) { onGoalPoint(m); });
  cmd_json_sub_ = create_subscription<std_msgs::msg::String>(
      "/nav/command_json", 10, [this](const std_msgs::msg::String::ConstSharedPtr m) { onCommandJson(m); });

  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 20);
  yaw_mode_pub_ = create_publisher<std_msgs::msg::UInt8>("/chassis/yaw_mode", 20);
  hole_pub_ = create_publisher<std_msgs::msg::Bool>("/chassis/pass_hole", 20);
  lock_tx_pub_ = create_publisher<std_msgs::msg::Bool>("/chassis/pause_tx", 10);
  pause_match_pub_ = create_publisher<std_msgs::msg::Bool>("/nav/pause_match_update", 10);
  path_pub_ = create_publisher<nav_msgs::msg::Path>("/nav/path", 5);
  status_pub_ = create_publisher<std_msgs::msg::String>("/nav/status_json", 10);

  const int period_ms = std::max(5, static_cast<int>(std::round(1000.0 / std::max(10.0f, engine_.config().control_rate_hz))));
  control_timer_ = create_wall_timer(
      std::chrono::milliseconds(period_ms), [this] { onTimer50Hz(); }, control_cb_group_);
  RCLCPP_INFO(get_logger(), "sentry_nav_core %.1fHz engine started (locked=%d, odom_timeout_s=%.3f)",
              1000.0 / period_ms, emergency_locked_, odom_timeout_s_);
}

NavNode::~NavNode() { blackbox_.stop(); }

void NavNode::onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  if (!std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
      !std::isfinite(msg->pose.pose.position.z) || !std::isfinite(msg->pose.pose.orientation.w) ||
      !std::isfinite(msg->pose.pose.orientation.x) || !std::isfinite(msg->pose.pose.orientation.y) ||
      !std::isfinite(msg->pose.pose.orientation.z)) {
    return;
  }
  Eigen::Isometry3d T_map_g = Eigen::Isometry3d::Identity();
  T_map_g.translation() = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y,
                                          msg->pose.pose.position.z);
  Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                       msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  if (q.norm() <= 1e-6) return;
  T_map_g.linear() = q.normalized().toRotationMatrix();

  // Single atomic TF lookup for map -> odom, deriving T_odom_gimbal = T_map_odom^-1 * T_map_g
  // so T_map_odom * T_odom_gimbal == T_map_g is ALWAYS exact and never mixes pre/post-reanchor TF edges!
  Eigen::Isometry3d T_mo = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_og = T_map_g;
  try {
    const auto tf_mo = tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
    const Eigen::Isometry3d cand_mo = isoFromTf(tf_mo);
    if (cand_mo.translation().allFinite() && cand_mo.linear().allFinite()) {
      T_mo = cand_mo;
      T_og = T_mo.inverse() * T_map_g;
    }
  } catch (const tf2::TransformException&) {
  }

  // Rotate body-frame (gimbal_nav) twist into map world frame using the message's own T_map_gimbal
  // so velocity transformation stays strictly time-consistent with msg->twist!
  const Eigen::Vector3d v_body(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                               msg->twist.twist.linear.z);
  const Eigen::Vector3d v_map = T_map_g.linear() * v_body;
  const auto rx_steady = std::chrono::steady_clock::now();

  std::lock_guard<std::mutex> lk(mtx_);
  T_map_odom_ = T_mo;
  T_odom_gimbal_ = T_og;
  vel_map_ = v_map.allFinite() ? Eigen::Vector2f(static_cast<float>(v_map.x()), static_cast<float>(v_map.y()))
                               : Eigen::Vector2f::Zero();
  has_odom_ = true;
  last_odom_rx_ = rx_steady;
}

void NavNode::onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  int ox = -1, oy = -1, oz = -1;
  for (const auto& f : msg->fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) continue;
    if (f.name == "x") ox = static_cast<int>(f.offset);
    else if (f.name == "y") oy = static_cast<int>(f.offset);
    else if (f.name == "z") oz = static_cast<int>(f.offset);
  }
  if (ox < 0 || oy < 0 || oz < 0 || msg->point_step == 0) return;
  if (static_cast<size_t>(ox) + sizeof(float) > msg->point_step ||
      static_cast<size_t>(oy) + sizeof(float) > msg->point_step ||
      static_cast<size_t>(oz) + sizeof(float) > msg->point_step) {
    return;
  }

  const size_t n_pts_cap = msg->data.size() / msg->point_step;
  const size_t n = std::min(static_cast<size_t>(msg->width) * static_cast<size_t>(msg->height), n_pts_cap);
  if (n == 0) return;
  std::vector<Eigen::Vector3f> pts;
  pts.reserve(n);
  const uint8_t* data = msg->data.data();

  Eigen::Isometry3d T_g_cloud = Eigen::Isometry3d::Identity();
  if (!msg->header.frame_id.empty() && msg->header.frame_id != gimbal_frame_) {
    try {
      T_g_cloud = isoFromTf(tf_buffer_->lookupTransform(gimbal_frame_, msg->header.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException&) {
    }
  }
  // Non-blocking lookup of odom -> gimbal_nav at cloud capture timestamp (never sleeps 20ms stalling callbacks!)
  Eigen::Isometry3d T_og_cloud = Eigen::Isometry3d::Identity();
  bool has_cloud_tf = false;
  try {
    const auto tf_og = tf_buffer_->lookupTransform(odom_frame_, gimbal_frame_, msg->header.stamp);
    T_og_cloud = isoFromTf(tf_og);
    has_cloud_tf = true;
  } catch (const tf2::TransformException&) {
    try {
      const auto tf_og = tf_buffer_->lookupTransform(odom_frame_, gimbal_frame_, tf2::TimePointZero);
      T_og_cloud = isoFromTf(tf_og);
      has_cloud_tf = true;
    } catch (const tf2::TransformException&) {
    }
  }
  const Eigen::Matrix3f R = T_g_cloud.linear().cast<float>();
  const Eigen::Vector3f t = T_g_cloud.translation().cast<float>();

  for (size_t i = 0; i < n; ++i) {
    const uint8_t* p = data + i * msg->point_step;
    float x = 0.f, y = 0.f, z = 0.f;
    std::memcpy(&x, p + ox, sizeof(float));
    std::memcpy(&y, p + oy, sizeof(float));
    std::memcpy(&z, p + oz, sizeof(float));
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      pts.push_back(R * Eigen::Vector3f(x, y, z) + t);
    }
  }

  std::lock_guard<std::mutex> lk(mtx_);
  latest_cloud_ = std::move(pts);
  latest_cloud_sensor_origin_gimbal_ = t.allFinite() ? t : Eigen::Vector3f::Zero();
  latest_cloud_T_odom_gimbal_ = has_cloud_tf ? T_og_cloud : T_odom_gimbal_;
  latest_cloud_has_pose_ = true;
  ++cloud_seq_;
}

void NavNode::onYawEnc(const std_msgs::msg::Float32::ConstSharedPtr msg) {
  if (!std::isfinite(msg->data)) return;
  std::lock_guard<std::mutex> lk(mtx_);
  yaw_enc_rad_ = msg->data;
}

void NavNode::onFoldState(const std_msgs::msg::UInt8::ConstSharedPtr msg) {
  if (msg->data > FOLD_FAULT) return;
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  fold_state_ = msg->data;
  has_fold_state_ = true;
  last_fold_state_rx_ = rx_steady;
}

void NavNode::onGoalValid(const std_msgs::msg::Bool::ConstSharedPtr msg) {
  if (msg->data) return;
  std::lock_guard<std::mutex> lk(mtx_);
  has_last_mcu_goal_ = false;
  mcu_goal_suppressed_ = false;
  if (goal_source_ == GoalSource::MCU) {
    has_goal_ = false;
    goal_source_ = GoalSource::NONE;
  }
}

void NavNode::onGoalPoint(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
  if (!std::isfinite(msg->point.x) || !std::isfinite(msg->point.y)) return;
  const Eigen::Vector2f incoming(static_cast<float>(msg->point.x), static_cast<float>(msg->point.y));
  std::lock_guard<std::mutex> lk(mtx_);
  const bool changed = !has_last_mcu_goal_ || (incoming - last_mcu_goal_xy_).norm() > 1e-3f;
  last_mcu_goal_xy_ = incoming;
  has_last_mcu_goal_ = true;
  if (changed) {
    // Any fresh MCU goal (startup, 0->1 goal_valid edge, or new coordinates) immediately takes control.
    mcu_goal_suppressed_ = false;
    goal_xy_ = incoming;
    has_goal_ = true;
    goal_source_ = GoalSource::MCU;
  } else if (!mcu_goal_suppressed_ && goal_source_ != GoalSource::WEBUI) {
    goal_xy_ = incoming;
    has_goal_ = true;
    goal_source_ = GoalSource::MCU;
  }
}

void NavNode::onCommandJson(const std_msgs::msg::String::ConstSharedPtr msg) {
  const std::string& js = msg->data;
  std::string action;
  if (!extractJsonString(js, "action", action)) return;

  if (action == "set_goal") {
    double gx = 0.0, gy = 0.0;
    if (extractJsonDouble(js, "x", gx) && extractJsonDouble(js, "y", gy)) {
      std::lock_guard<std::mutex> lk(mtx_);
      goal_xy_ = Eigen::Vector2f(static_cast<float>(gx), static_cast<float>(gy));
      has_goal_ = true;
      goal_source_ = GoalSource::WEBUI;
      mcu_goal_suppressed_ = has_last_mcu_goal_;
    }
  } else if (action == "clear_goal") {
    std::lock_guard<std::mutex> lk(mtx_);
    has_goal_ = false;
    goal_source_ = GoalSource::NONE;
    mcu_goal_suppressed_ = has_last_mcu_goal_;
  } else if (action == "set_lock") {
    bool locked = true;
    if (extractJsonBool(js, "locked", locked)) {
      std::lock_guard<std::mutex> lk(mtx_);
      emergency_locked_ = locked;
    }
  } else if (action == "set_use_prior") {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    bool up = true;
    if (extractJsonBool(js, "use_prior_terrain_map", up)) engine_.setUsePriorTerrain(up);
    bool fpc = false;
    if (extractJsonBool(js, "allow_free_prior_ray_clear", fpc)) {
      engine_.setAllowFreePriorRayClear(fpc);
      RCLCPP_INFO(get_logger(), "Live updated allow_free_prior_ray_clear -> %d", fpc ? 1 : 0);
    }
  } else if (action == "set_free_prior_clear") {
    bool fpc = false;
    if (extractJsonBool(js, "allow_free_prior_ray_clear", fpc)) {
      std::lock_guard<std::mutex> elk(engine_mtx_);
      engine_.setAllowFreePriorRayClear(fpc);
      RCLCPP_INFO(get_logger(), "Live updated allow_free_prior_ray_clear -> %d", fpc ? 1 : 0);
    }
  } else if (action == "reload_map") {
    reloadMapFromConfig();
  } else if (action == "set_quick_params" || action == "set_obs_z_max" || action == "set_max_vel") {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    double zmax = 0.0;
    if (extractJsonDouble(js, "obs_z_max_m", zmax) || extractJsonDouble(js, "normal_obs_z_max_m", zmax)) {
      engine_.setObsZMax(static_cast<float>(zmax));
      RCLCPP_INFO(get_logger(), "Live updated unified obs_z_max_m -> %.3fm", engine_.obsZMax());
    }
    double vmax = 0.0;
    if (extractJsonDouble(js, "max_vel_xy_mps", vmax)) {
      engine_.setMaxVelXy(static_cast<float>(vmax));
      RCLCPP_INFO(get_logger(), "Live updated max_vel_xy_mps -> %.2fm/s", engine_.maxVelXy());
    }
  }
}

void NavNode::reloadMapFromConfig() {
  if (config_path_.empty() || !std::filesystem::exists(config_path_)) return;
  double new_odom_timeout = -1.0;
  double new_fold_timeout = -1.0;
  {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    std::string err;
    if (!engine_.loadConfigYaml(config_path_, &err)) {
      RCLCPP_WARN(get_logger(), "Hot-reload nav config failed: %s", err.c_str());
      return;
    }
    if (std::isfinite(engine_.config().odom_timeout_s) && engine_.config().odom_timeout_s > 0.0f) {
      new_odom_timeout = static_cast<double>(engine_.config().odom_timeout_s);
    }
    if (std::isfinite(engine_.config().fold_state_timeout_s) && engine_.config().fold_state_timeout_s > 0.0f) {
      new_fold_timeout = static_cast<double>(engine_.config().fold_state_timeout_s);
    }
    std::string terrain_path;
    try {
      const YAML::Node root = YAML::LoadFile(config_path_);
      if (const auto ar = root["arena"]; ar && ar["terrain_file"]) {
        std::filesystem::path tf(ar["terrain_file"].as<std::string>());
        if (tf.extension() == ".msgpack") tf.replace_extension(".bin");
        if (tf.is_relative()) {
          const auto ws_root = std::filesystem::absolute(config_path_).parent_path().parent_path();
          if (std::filesystem::exists(ws_root / tf)) tf = ws_root / tf;
        }
        terrain_path = tf.string();
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Hot-reload YAML parse error (%s): %s", config_path_.c_str(), e.what());
      return;
    }
    if (!terrain_path.empty() && std::filesystem::exists(terrain_path)) {
      if (engine_.loadTerrainBin(terrain_path, &err)) {
        loaded_terrain_path_ = terrain_path;
        const auto& tg = engine_.terrain();
        RCLCPP_INFO(get_logger(),
                    "Hot-reloaded 2.5D terrain.bin: %s (%dx%d @ %.3fm, origin=[%.3f, %.3f])",
                    terrain_path.c_str(), tg.width(), tg.height(), tg.resolution(), tg.originX(), tg.originY());
      } else {
        RCLCPP_WARN(get_logger(), "Hot-reload terrain.bin failed (%s): %s", terrain_path.c_str(), err.c_str());
      }
    } else {
      engine_.clearTerrain();
      loaded_terrain_path_.clear();
    }
  }
  // Clear active goal & refresh timeout parameters outside engine_mtx_ (maintains lock ordering!)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    has_goal_ = false;
    goal_source_ = GoalSource::NONE;
    mcu_goal_suppressed_ = has_last_mcu_goal_;
    if (new_odom_timeout > 0.0) odom_timeout_s_ = new_odom_timeout;
    if (new_fold_timeout > 0.0) fold_state_timeout_s_ = new_fold_timeout;
  }
}

void NavNode::onTimer50Hz() {
  NavStepInput in;
  in.now_s = now().seconds();
  const auto now_steady = std::chrono::steady_clock::now();
  OdomFreshnessStatus freshness;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    freshness = evaluateOdomFreshness(has_odom_, last_odom_rx_, now_steady, odom_timeout_s_);
    in.has_odom = freshness.ever_received;
    in.odom_fresh = freshness.fresh;
    in.T_map_odom = T_map_odom_;
    in.T_odom_gimbal = T_odom_gimbal_;
    in.vel_map = vel_map_;
    in.yaw_enc_rad = yaw_enc_rad_;

    const auto fold_freshness =
        evaluateOdomFreshness(has_fold_state_, last_fold_state_rx_, now_steady, fold_state_timeout_s_);
    in.has_fold_state = fold_freshness.fresh;
    in.fold_state = fold_freshness.fresh ? fold_state_ : FOLD_UNFOLDED;

    if (freshness.fresh) {
      // Estimate TRUE world-frame chassis angular velocity d(yaw_gimbal - yaw_enc)/dt.
      // Differentiating raw yaw_enc alone conflates fast turret motion with chassis spin!
      const Eigen::Isometry3d T_mg_now = T_map_odom_ * T_odom_gimbal_;
      const float yaw_g_now = static_cast<float>(std::atan2(T_mg_now.linear()(1, 0), T_mg_now.linear()(0, 0)));
      const float yaw_b_now = yaw_g_now - yaw_enc_rad_;
      if (has_last_yaw_base_) {
        const double dt = in.now_s - last_yaw_base_s_;
        if (dt > 1e-3 && dt < 0.25) {
          const float dy = std::atan2(std::sin(yaw_b_now - last_yaw_base_rad_),
                                      std::cos(yaw_b_now - last_yaw_base_rad_));
          const float raw_rate = dy / static_cast<float>(dt);
          spin_rate_radps_ = 0.65f * spin_rate_radps_ + 0.35f * raw_rate;
        }
      }
      last_yaw_base_rad_ = yaw_b_now;
      last_yaw_base_s_ = in.now_s;
      has_last_yaw_base_ = true;
    } else {
      has_last_yaw_base_ = false;
      spin_rate_radps_ = 0.f;
    }
    in.spin_rate_radps = spin_rate_radps_;
    in.has_goal = has_goal_;
    in.goal_xy = goal_xy_;
    in.emergency_locked = emergency_locked_;
    if (cloud_seq_ != last_ingested_cloud_seq_) {
      in.cloud_in_gimbal = latest_cloud_;
      in.sensor_origin_in_gimbal = latest_cloud_sensor_origin_gimbal_;
      in.T_odom_gimbal_cloud = latest_cloud_T_odom_gimbal_;
      in.has_cloud_pose = latest_cloud_has_pose_;
      in.has_new_cloud = true;
      last_ingested_cloud_seq_ = cloud_seq_;
    } else {
      in.has_new_cloud = false;
      in.has_cloud_pose = false;
    }
  }

  if (!freshness.fresh) {
    if (last_odom_fresh_) {
      RCLCPP_WARN(get_logger(),
                  "Localization odometry stale (age=%.3fs > %.3fs); zeroing /cmd_vel and holding goal",
                  freshness.age_s, odom_timeout_s_);
    } else if (!freshness.ever_received && !logged_waiting_odom_) {
      RCLCPP_INFO(get_logger(),
                  "Waiting for initial /localization/odometry; outputting zero /cmd_vel");
      logged_waiting_odom_ = true;
    }
  } else if (!last_odom_fresh_) {
    RCLCPP_INFO(get_logger(), "Localization odometry fresh; navigation control active");
    logged_waiting_odom_ = false;
  }
  last_odom_fresh_ = freshness.fresh;

  NavStepOutput out;
  {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    out = engine_.step(in);
  }

  auto pause_match = std::make_unique<std_msgs::msg::Bool>();
  pause_match->data = out.pause_match_update;
  pause_match_pub_->publish(std::move(pause_match));

  auto lock_msg = std::make_unique<std_msgs::msg::Bool>();
  lock_msg->data = out.pause_tx_for_lock;
  lock_tx_pub_->publish(std::move(lock_msg));

  auto ym = std::make_unique<std_msgs::msg::UInt8>();
  ym->data = out.yaw_mode;
  yaw_mode_pub_->publish(std::move(ym));

  auto hole = std::make_unique<std_msgs::msg::Bool>();
  hole->data = (out.is_through_hole != 0);
  hole_pub_->publish(std::move(hole));

  if (!out.pause_tx_for_lock) {
    auto tw = std::make_unique<geometry_msgs::msg::Twist>();
    tw->linear.x = out.vx_gimbal;
    tw->linear.y = out.vy_gimbal;
    tw->angular.z = out.wr_radps;
    cmd_vel_pub_->publish(std::move(tw));
  }

  ++tick_count_;
  const Eigen::Isometry3d T_mg = in.T_map_odom * in.T_odom_gimbal;
  const Eigen::Vector2f pos = T_mg.translation().head<2>().cast<float>();
  const float yaw_g = static_cast<float>(std::atan2(T_mg.linear()(1, 0), T_mg.linear()(0, 0)));
  const float yaw_b = yaw_g - in.yaw_enc_rad;

  // Publish WebUI telemetry at 10Hz (every 5 ticks) and blackbox at ~17-20Hz (every 3 ticks)
  if (tick_count_ % 5 == 0) {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    publishTelemetryLocked(out, pos, yaw_g, yaw_b, in.has_goal, in.goal_xy);
  }
  if (tick_count_ % 3 == 0) {
    std::ostringstream bb;
    bb << std::fixed << std::setprecision(3)
       << "{\"t\":" << in.now_s
       << ",\"x\":" << pos.x() << ",\"y\":" << pos.y()
       << ",\"yaw_g\":" << yaw_g << ",\"yaw_b\":" << yaw_b
       << ",\"gx\":" << in.goal_xy.x() << ",\"gy\":" << in.goal_xy.y()
       << ",\"vx\":" << out.vx_gimbal << ",\"vy\":" << out.vy_gimbal << ",\"wr\":" << out.wr_radps
       << ",\"yaw_mode\":" << static_cast<int>(out.yaw_mode)
       << ",\"fold_state\":" << static_cast<int>(out.fold_state)
       << ",\"mode\":\"" << passageModeName(out.passage_mode) << "\""
       << ",\"state\":\"" << out.nav_state << "\""
       << ",\"td_s\":" << out.tunnel_duck_elapsed_s
       << ",\"cl\":" << out.min_clearance_m << ",\"ms\":" << out.mppi_ms << "}";
    blackbox_.enqueue(bb.str());
  }
}

void NavNode::publishTelemetryLocked(const NavStepOutput& out, const Eigen::Vector2f& pos_xy,
                                     float yaw_gimbal, float yaw_base,
                                     bool has_goal_snap, const Eigen::Vector2f& goal_snap) {
  if (!out.plan.path.empty()) {
    nav_msgs::msg::Path pmsg;
    pmsg.header.stamp = now();
    pmsg.header.frame_id = map_frame_;
    pmsg.poses.reserve(out.plan.path.size());
    for (const auto& pt : out.plan.path) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = pmsg.header;
      ps.pose.position.x = pt.x();
      ps.pose.position.y = pt.y();
      ps.pose.orientation.w = 1.0;
      pmsg.poses.push_back(ps);
    }
    path_pub_->publish(pmsg);
  }

  std::ostringstream os;
  os << std::fixed << std::setprecision(3)
     << "{\"nav_state\":\"" << out.nav_state << "\","
     << "\"passage_mode\":\"" << passageModeName(out.passage_mode) << "\","
     << "\"plan_status\":\"" << out.plan.status << "\","
     << "\"detail\":\"" << out.detail << "\","
     << "\"yaw_mode\":" << static_cast<int>(out.yaw_mode) << ","
     << "\"fold_state\":" << static_cast<int>(out.fold_state) << ","
     << "\"fold_state_name\":\"" << foldStateName(out.fold_state) << "\","
     << "\"fold_state_fresh\":" << (out.fold_state_fresh ? "true" : "false") << ","
     << "\"waiting_for_fold\":" << (out.waiting_for_fold ? "true" : "false") << ","
     << "\"fold_fault_active\":" << (out.fold_fault_active ? "true" : "false") << ","
     << "\"is_through_hole\":" << static_cast<int>(out.is_through_hole) << ","
     << "\"tunnel_duck_elapsed_s\":" << out.tunnel_duck_elapsed_s << ","
     << "\"tunnel_retreating\":" << (out.tunnel_retreating ? "true" : "false") << ","
     << "\"tunnel_timeout_count\":" << out.tunnel_timeout_count << ","
     << "\"emergency_locked\":" << (out.pause_tx_for_lock ? "true" : "false") << ","
     << "\"pause_match_update\":" << (out.pause_match_update ? "true" : "false") << ","
     << "\"pos\":{\"x\":" << pos_xy.x() << ",\"y\":" << pos_xy.y()
     << ",\"yaw_gimbal\":" << yaw_gimbal << ",\"yaw_base\":" << yaw_base << "},"
     << "\"goal\":{\"has\":" << (has_goal_snap ? "true" : "false")
     << ",\"x\":" << goal_snap.x() << ",\"y\":" << goal_snap.y()
     << ",\"dist\":" << out.dist_to_goal_m << "},"
     << "\"cmd\":{\"vx\":" << out.vx_gimbal << ",\"vy\":" << out.vy_gimbal
     << ",\"wr\":" << out.wr_radps << "},"
     << "\"min_clearance_m\":" << out.min_clearance_m << ","
     << "\"mppi_ms\":" << out.mppi_ms << ","
     << "\"obs_z_max_m\":" << engine_.obsZMax() << ","
     << "\"max_vel_xy_mps\":" << engine_.maxVelXy() << ","
     << "\"use_prior_terrain_map\":" << (engine_.config().use_prior_terrain_map ? "true" : "false") << ","
     << "\"allow_free_prior_ray_clear\":" << (engine_.allowFreePriorRayClear() ? "true" : "false") << ","
     << "\"loaded_terrain_path\":\"" << loaded_terrain_path_ << "\","
     << "\"path\":[";
  const size_t pstep = std::max<size_t>(1, out.plan.path.size() / 80);
  bool first = true;
  for (size_t i = 0; i < out.plan.path.size(); i += pstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << out.plan.path[i].x() << "," << out.plan.path[i].y() << "]";
  }
  os << "],\"mppi_traj\":[";
  first = true;
  for (const auto& pt : out.mppi.best_trajectory) {
    if (!first) os << ",";
    first = false;
    os << "[" << pt.x() << "," << pt.y() << "]";
  }

  // Export compact live obstacle map cells (fused static+wall and dynamic obstacles) for WebUI
  const auto& cm = engine_.costmap();
  const auto& fused = cm.fusedOccupied();
  const auto& dyn = cm.dynamicOccupied();
  const int cw = cm.width();
  const int ch = cm.height();
  std::vector<Eigen::Vector2f> static_cells;
  std::vector<Eigen::Vector2f> dyn_cells;
  static_cells.reserve(512);
  dyn_cells.reserve(256);
  for (int r = 0; r < ch; r += 2) {
    for (int c = 0; c < cw; c += 2) {
      const size_t idx = static_cast<size_t>(r) * cw + c;
      if (idx < dyn.size() && dyn[idx]) {
        float wx = 0.f, wy = 0.f;
        cm.cellToWorld(c, r, wx, wy);
        dyn_cells.emplace_back(wx, wy);
      } else if (idx < fused.size() && fused[idx]) {
        float wx = 0.f, wy = 0.f;
        cm.cellToWorld(c, r, wx, wy);
        static_cells.emplace_back(wx, wy);
      }
    }
  }
  os << std::setprecision(2) << "],\"obs_static\":[";
  const size_t sstep = std::max<size_t>(1, static_cells.size() / 1800);
  first = true;
  for (size_t i = 0; i < static_cells.size(); i += sstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << static_cells[i].x() << "," << static_cells[i].y() << "]";
  }
  os << "],\"obs_dyn\":[";
  const size_t dstep = std::max<size_t>(1, dyn_cells.size() / 240);
  first = true;
  for (size_t i = 0; i < dyn_cells.size(); i += dstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << dyn_cells[i].x() << "," << dyn_cells[i].y() << "]";
  }
  os << "]}";

  std_msgs::msg::String sm;
  sm.data = os.str();
  status_pub_->publish(sm);
}

}  // namespace sentry_nav_core

RCLCPP_COMPONENTS_REGISTER_NODE(sentry_nav_core::NavNode)
