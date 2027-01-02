#include "pnav_localization/localizer_node.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <rclcpp_components/register_node_macro.hpp>
#include <sstream>

namespace pnav_localization {
namespace {

inline double yawOf(const Eigen::Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }

inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

inline Eigen::Isometry3d isoFromPoseMsg(const geometry_msgs::msg::Pose& p) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(p.position.x, p.position.y, p.position.z);
  Eigen::Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
  if (q.norm() > 1e-6) T.linear() = q.normalized().toRotationMatrix();
  return T;
}

inline geometry_msgs::msg::TransformStamped makeTf(
    const builtin_interfaces::msg::Time& stamp,
    const std::string& parent,
    const std::string& child,
    const Eigen::Isometry3d& T) {
  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp = stamp;
  tf.header.frame_id = parent;
  tf.child_frame_id = child;
  tf.transform.translation.x = T.translation().x();
  tf.transform.translation.y = T.translation().y();
  tf.transform.translation.z = T.translation().z();
  const Eigen::Quaterniond q(T.linear());
  tf.transform.rotation.x = q.x();
  tf.transform.rotation.y = q.y();
  tf.transform.rotation.z = q.z();
  tf.transform.rotation.w = q.w();
  return tf;
}

PointList decodeCloudXYZ(const sensor_msgs::msg::PointCloud2& msg) {
  int ox = -1, oy = -1, oz = -1;
  for (const auto& f : msg.fields) {
    if (f.datatype != sensor_msgs::msg::PointField::FLOAT32) continue;
    if (f.name == "x") ox = static_cast<int>(f.offset);
    else if (f.name == "y") oy = static_cast<int>(f.offset);
    else if (f.name == "z") oz = static_cast<int>(f.offset);
  }
  PointList out;
  if (ox < 0 || oy < 0 || oz < 0 || msg.point_step == 0) return out;
  const uint32_t step = msg.point_step;
  if (static_cast<uint32_t>(ox) + sizeof(float) > step ||
      static_cast<uint32_t>(oy) + sizeof(float) > step ||
      static_cast<uint32_t>(oz) + sizeof(float) > step) {
    return out;
  }
  const size_t declared = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  const size_t max_in_buf = msg.data.size() / static_cast<size_t>(step);
  const size_t n = std::min(declared, max_in_buf);
  out.reserve(n);
  const uint8_t* data = msg.data.data();
  for (size_t i = 0; i < n; ++i) {
    const uint8_t* ptr = data + i * step;
    float x = 0.f, y = 0.f, z = 0.f;
    std::memcpy(&x, ptr + ox, sizeof(float));
    std::memcpy(&y, ptr + oy, sizeof(float));
    std::memcpy(&z, ptr + oz, sizeof(float));
    if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
      out.emplace_back(x, y, z);
    }
  }
  return out;
}

std::string jsonEscape(const std::string& s) {
  std::string out;
  out.reserve(s.size() + 8);
  for (char c : s) {
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else out += c;
  }
  return out;
}

// Minimal flat JSON string/number extractor for WebUI control messages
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

}  // namespace

LocalizerNode::LocalizerNode(const rclcpp::NodeOptions& options)
    : Node("pnav_localizer", options) {
  config_path_ = declare_parameter<std::string>("navigation_config", "config/navigation.yaml");
  session_dir_ = declare_parameter<std::string>("session_dir", "logs/latest");
  map_frame_ = declare_parameter<std::string>("map_frame", "map");
  odom_frame_ = declare_parameter<std::string>("odom_frame", "lio_odom");
  sensor_frame_ = declare_parameter<std::string>("sensor_frame", "mid360_imu_link");
  body_frame_ = declare_parameter<std::string>("body_frame", "gimbal_nav");

  loadNavigationConfig(config_path_);

  // Initialize T_map_odom from spawn_pose_self + terrain ground elevation so pose is valid before matching!
  T_map_odom_ = Eigen::Isometry3d::Identity();
  T_map_odom_.linear() = Eigen::AngleAxisd(spawn_yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_map_odom_.translation() =
      Eigen::Vector3d(spawn_x_, spawn_y_, targetAnchorZ(spawn_x_, spawn_y_, use_prior_terrain_map_));
  last_T_map_body_ = T_map_odom_;

  // Configure background power-safe auto-mappers:
  // 1) auto_mapper_ -> prior_low.pcd (low-band static walls for ICP matching)
  // 2) full_mapper_ -> map_full.pcd  (floor + walls + 250mm tunnel roofs for custom-venue terrain annotation)
  // When use_prior_terrain_map_ == false, ROI clipping is disabled so unfamiliar rooms map freely in all 4 quadrants.
  syncAutoMapperConfig();
  auto_mapper_.start();
  full_mapper_.start();

  // Dedicated callback group for 200Hz /frontend/odometry so heavy ICP / status / command callbacks
  // on the default group can NEVER stall 200Hz TF and odometry output.
  pred_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions pred_opts;
  pred_opts.callback_group = pred_cb_group_;

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/localization/odometry", 20);
  health_pub_ = create_publisher<localization_interfaces::msg::LocalizationHealth>(
      "/localization/health", 20);
  status_pub_ = create_publisher<std_msgs::msg::String>("/localization/status_json", 10);

  pred_sub_ = create_subscription<localization_interfaces::msg::FrontendOdometry>(
      "/frontend/odometry", 50,
      [this](localization_interfaces::msg::FrontendOdometry::ConstSharedPtr m) {
        onFrontendOdometry(std::move(m));
      },
      pred_opts);
  frame_sub_ = create_subscription<localization_interfaces::msg::FrontendFrame>(
      "/frontend/frame", 10,
      [this](localization_interfaces::msg::FrontendFrame::ConstSharedPtr m) {
        onFrontendFrame(std::move(m));
      });
  session_sub_ = create_subscription<localization_interfaces::msg::FrontendSession>(
      "/frontend/session", rclcpp::QoS(5).reliable().transient_local(),
      [this](localization_interfaces::msg::FrontendSession::ConstSharedPtr m) {
        onFrontendSession(std::move(m));
      });
  pause_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/nav/pause_match_update", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(state_mtx_);
        pause_match_update_ = m->data;
        mid_match_reloc_.setPaused(m->data);
      });
  cmd_sub_ = create_subscription<std_msgs::msg::String>(
      "/localization/command_json", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) { onCommandJson(std::move(m)); });

  trigger_match_srv_ = create_service<std_srvs::srv::Trigger>(
      "/localization/trigger_match",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr req,
             std_srvs::srv::Trigger::Response::SharedPtr res) { onTriggerMatch(req, res); });

  health_timer_ = create_wall_timer(std::chrono::milliseconds(40), [this] { publishHealth(); });
  status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { publishStatusJson(); });

  RCLCPP_INFO(get_logger(),
              "pnav_localizer ready (prior=%zu pts, switches=[prior=%d, startup=%d, cont=%d, mid_reloc=%d], spawn=[%.2f,%.2f,%.2f])",
              cached_prior_pts_.load(), use_prior_terrain_map_, match_on_startup_,
              continuous_match_correction_, mid_match_reloc_.enabled(), spawn_x_, spawn_y_, spawn_yaw_);
}

LocalizerNode::~LocalizerNode() {
  {
    std::lock_guard<std::mutex> lk(match_thread_mtx_);
    if (match_thread_.joinable()) match_thread_.join();
  }
  auto_mapper_.stop();
  full_mapper_.stop();
}

void LocalizerNode::refreshMatcherCacheLocked() {
  // Assumes matcher_mtx_ is locked.
  const auto& mc = matcher_.config();
  cached_match_z_min_.store(mc.match_z_min_m, std::memory_order_relaxed);
  cached_match_z_max_.store(mc.match_z_max_m, std::memory_order_relaxed);
  cached_search_radius_m_.store(mc.search_radius_m, std::memory_order_relaxed);
  cached_prior_pts_.store(matcher_.priorPointCount(), std::memory_order_relaxed);
  cached_has_prior_.store(matcher_.hasPrior(), std::memory_order_relaxed);
}

void LocalizerNode::reloadPriorLocked() {
  // Assumes matcher_mtx_ is locked.
  std::string pcd_path;
  bool has_terr = false;
  double min_tz = 0.0, max_tz = 0.0;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    pcd_path = prior_pcd_path_;
    has_terr = terrain_elev_ && terrain_elev_->valid();
    min_tz = min_terrain_z_;
    max_tz = max_terrain_z_;
  }
  const auto& mc = matcher_.config();
  if (!pcd_path.empty() && std::filesystem::exists(pcd_path)) {
    std::string err;
    const float prior_z_min = has_terr ? static_cast<float>(min_tz) + mc.match_z_min_m : -100.0f;
    const float prior_z_max = has_terr ? static_cast<float>(max_tz) + mc.match_z_max_m : -100.0f;
    if (!matcher_.loadPriorFile(pcd_path, &err, prior_z_min, prior_z_max)) {
      RCLCPP_WARN(get_logger(), "Failed loading prior %s: %s", pcd_path.c_str(), err.c_str());
    }
  }
  refreshMatcherCacheLocked();
}

void LocalizerNode::syncAutoMapperConfig() {
  bool use_prior = false;
  bool has_terr = false;
  double min_tz = 0.0, max_tz = 0.0;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    use_prior = use_prior_terrain_map_;
    has_terr = terrain_elev_ && terrain_elev_->valid();
    min_tz = min_terrain_z_;
    max_tz = max_terrain_z_;
  }
  MatcherConfig mc;
  bool has_prior_roi = false;
  float rx0 = -32.f, rx1 = 32.f, ry0 = -32.f, ry1 = 32.f;
  {
    std::lock_guard<std::mutex> mlk(matcher_mtx_);
    mc = matcher_.config();
    if (use_prior) {
      has_prior_roi = matcher_.priorBoundsXY(rx0, rx1, ry0, ry1);
    }
  }

  AutoMapperConfig am_cfg;
  am_cfg.voxel_size_m = 0.05f;
  if (use_prior && has_terr) {
    am_cfg.z_min_m = static_cast<float>(min_tz) + mc.match_z_min_m;
    am_cfg.z_max_m = static_cast<float>(max_tz) + mc.match_z_max_m;
  } else if (use_prior) {
    am_cfg.z_min_m = mc.match_z_min_m;
    am_cfg.z_max_m = mc.match_z_max_m;
  } else {
    // In no-prior / unfamiliar-room mode, onFrontendFrame filters pts_map_low relative to live
    // robot_floor_z; keep auto_mapper_ vertical bounds wide so multi-floor ramps aren't clipped.
    am_cfg.z_min_m = -2.0f;
    am_cfg.z_max_m = 4.0f;
  }
  am_cfg.z_max_m = std::max(am_cfg.z_max_m, am_cfg.z_min_m + 0.10f);
  am_cfg.arena_length_m = mc.arena_length_m;
  am_cfg.arena_width_m = mc.arena_width_m;
  am_cfg.use_explicit_roi = has_prior_roi;
  am_cfg.roi_xmin_m = rx0;
  am_cfg.roi_xmax_m = rx1;
  am_cfg.roi_ymin_m = ry0;
  am_cfg.roi_ymax_m = ry1;
  am_cfg.save_period_s = auto_map_save_period_s_;
  am_cfg.output_pcd_path = (std::filesystem::path(session_dir_) / "auto_map" / "prior_low.pcd").string();
  auto_mapper_.configure(am_cfg);

  AutoMapperConfig full_cfg = am_cfg;
  if (use_prior && has_terr) {
    full_cfg.z_min_m = static_cast<float>(min_tz) - 0.30f;
    full_cfg.z_max_m = static_cast<float>(max_tz) + 1.80f;
  } else {
    full_cfg.z_min_m = -2.0f;
    full_cfg.z_max_m = 4.0f;
  }
  full_cfg.max_voxels = 220000;
  full_cfg.output_pcd_path = (std::filesystem::path(session_dir_) / "auto_map" / "map_full.pcd").string();
  full_mapper_.configure(full_cfg);
}

void LocalizerNode::loadNavigationConfig(const std::string& path) {
  if (!std::filesystem::exists(path)) {
    RCLCPP_WARN(get_logger(), "Config %s not found; using built-in struct defaults", path.c_str());
    return;
  }
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_logger(), "Failed parsing YAML config %s: %s; keeping previous settings",
                 path.c_str(), e.what());
    return;
  }

  bool use_prior = use_prior_terrain_map_;
  bool match_startup = match_on_startup_;
  bool cont_match = continuous_match_correction_;
  MidMatchRelocConfig mid_reloc_cfg = mid_match_reloc_.config();
  double sp_x = spawn_x_, sp_y = spawn_y_, sp_yaw = spawn_yaw_;
  double body_h = body_height_m_;
  std::string new_prior_path;
  std::string new_terrain_path;
  TerrainElevation new_terrain;
  double new_min_z = 0.0, new_max_z = 0.0;

  if (const auto sw = root["switches"]) {
    use_prior = sw["use_prior_terrain_map"].as<bool>(use_prior);
    match_startup = sw["match_on_startup"].as<bool>(match_startup);
    cont_match = sw["continuous_match_correction"].as<bool>(cont_match);
    mid_reloc_cfg.enabled = sw["mid_match_relocalization"].as<bool>(mid_reloc_cfg.enabled);
  }

  MatcherConfig mc;
  if (const auto ar = root["arena"]) {
    mc.arena_length_m = ar["length_m"].as<float>(8.0f);
    mc.arena_width_m = ar["width_m"].as<float>(12.0f);
    if (const auto sp = ar["spawn_pose_self"]; sp && sp.size() == 3) {
      sp_x = sp[0].as<double>();
      sp_y = sp[1].as<double>();
      sp_yaw = sp[2].as<double>();
    }
    body_h = ar["gimbal_height_m"]
                 ? ar["gimbal_height_m"].as<double>(0.05)
                 : ar["sensor_height_m"].as<double>(0.05);
    const std::string pdir = ar["prior_map_dir"].as<std::string>("");
    if (!pdir.empty()) {
      std::filesystem::path dir_p(pdir);
      if (dir_p.is_relative()) {
        const auto ws_root = std::filesystem::absolute(path).parent_path().parent_path();
        if (std::filesystem::exists(ws_root / dir_p)) dir_p = ws_root / dir_p;
      }
      const std::filesystem::path p1 = dir_p / "prior_low.pcd";
      const std::filesystem::path p2 = dir_p / "map.pcd";
      new_prior_path = std::filesystem::exists(p1) ? p1.string() : p2.string();
    }
    std::string tfile = ar["terrain_file"].as<std::string>("");
    if (tfile.empty() && !pdir.empty()) {
      tfile = (std::filesystem::path(pdir) / "terrain.bin").string();
    }
    if (!tfile.empty()) {
      std::filesystem::path tp(tfile);
      if (tp.extension() == ".msgpack") tp.replace_extension(".bin");
      if (tp.is_relative()) {
        const auto ws_root = std::filesystem::absolute(path).parent_path().parent_path();
        if (std::filesystem::exists(ws_root / tp)) tp = ws_root / tp;
      }
      new_terrain_path = tp.string();
      std::string terr_err;
      if (std::filesystem::exists(tp) && new_terrain.loadBin(tp.string(), &terr_err)) {
        new_min_z = new_terrain.minPassableZ();
        new_max_z = new_terrain.maxPassableZ();
        RCLCPP_INFO(get_logger(), "Loaded terrain elevation %s (spawn_ground_z=%.3fm, ground_z=[%.3f..%.3f]m)",
                    tp.string().c_str(), new_terrain.groundZAt(sp_x, sp_y, 0.0),
                    new_min_z, new_max_z);
      } else if (std::filesystem::exists(tp)) {
        RCLCPP_WARN(get_logger(), "Failed loading terrain elevation %s: %s", tp.string().c_str(), terr_err.c_str());
      }
    }
  }
  if (const auto mt = root["matcher"]) {
    accum_window_s_ = mt["accum_window_s"].as<double>(0.35);
    max_accum_frames_ = mt["max_accum_frames"].as<int>(4);
    mc.voxel_size_m = mt["voxel_size_m"].as<float>(0.08f);
    mc.match_z_min_m = mt["match_z_min_m"].as<float>(0.08f);
    mc.match_z_max_m = mt["match_z_max_m"].as<float>(1.00f);
    mc.roi_margin_m = mt["roi_margin_m"].as<float>(0.50f);
    mc.search_radius_m = mt["search_radius_m"].as<float>(2.5f);
    mc.yaw_search_step_deg = mt["yaw_search_step_deg"].as<float>(10.0f);
    mc.huber_delta_m = mt["huber_delta_m"].as<float>(0.15f);
    mc.good_inlier_ratio = mt["good_inlier_ratio"].as<float>(0.55f);
    mc.warn_inlier_ratio = mt["warn_inlier_ratio"].as<float>(0.35f);
    mc.good_rmse_m = mt["good_rmse_m"].as<float>(0.08f);
    continuous_period_s_ = mt["continuous_period_s"].as<double>(0.5);
    soft_max_trans_step_m_ = mt["soft_max_trans_step_m"].as<double>(0.03);
    soft_max_rot_step_rad_ = mt["soft_max_rot_step_deg"].as<double>(1.5) * M_PI / 180.0;
    soft_max_z_step_m_ = std::clamp(mt["soft_max_z_step_m"].as<double>(0.02), 0.002, 0.25);
    mid_reloc_cfg.degraded_trigger_s =
        mt["mid_match_degraded_trigger_s"].as<double>(mid_reloc_cfg.degraded_trigger_s);
    mid_reloc_cfg.min_consecutive_red =
        mt["mid_match_min_consecutive_red"].as<int>(mid_reloc_cfg.min_consecutive_red);
    mid_reloc_cfg.cooldown_s =
        mt["mid_match_cooldown_s"].as<double>(mid_reloc_cfg.cooldown_s);
    mid_reloc_cfg.search_radius_m =
        mt["mid_match_search_radius_m"].as<double>(mid_reloc_cfg.search_radius_m);
    mc.degeneracy_eigen_ratio = mt["degeneracy_eigen_ratio"].as<float>(0.05f);
    if (mt["auto_map_save_period_s"]) {
      const double save_period = mt["auto_map_save_period_s"].as<double>(auto_map_save_period_s_);
      if (std::isfinite(save_period) && save_period > 0.0) {
        auto_map_save_period_s_ = std::max(1.0, save_period);
      } else {
        RCLCPP_WARN(get_logger(),
                    "Ignoring invalid matcher.auto_map_save_period_s=%.3f; keeping %.1fs",
                    save_period, auto_map_save_period_s_);
      }
    }
  }
  {
    std::lock_guard<std::mutex> mlk(matcher_mtx_);
    matcher_.setConfig(mc);
    matcher_.setTerrainElevation(new_terrain.valid() ? &new_terrain : nullptr);
    if (!new_prior_path.empty() && std::filesystem::exists(new_prior_path)) {
      std::string err;
      const float prior_z_min = new_terrain.valid()
                                    ? static_cast<float>(new_min_z) + mc.match_z_min_m
                                    : -100.0f;
      const float prior_z_max = new_terrain.valid()
                                    ? static_cast<float>(new_max_z) + mc.match_z_max_m
                                    : -100.0f;
      if (!matcher_.loadPriorFile(new_prior_path, &err, prior_z_min, prior_z_max)) {
        RCLCPP_WARN(get_logger(), "Failed loading prior %s: %s", new_prior_path.c_str(), err.c_str());
      }
    }
    refreshMatcherCacheLocked();
  }
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    use_prior_terrain_map_ = use_prior;
    match_on_startup_ = match_startup;
    continuous_match_correction_ = cont_match;
    mid_match_reloc_.configure(mid_reloc_cfg);
    spawn_x_ = sp_x;
    spawn_y_ = sp_y;
    spawn_yaw_ = sp_yaw;
    body_height_m_ = body_h;
    prior_pcd_path_ = new_prior_path;
    terrain_file_path_ = new_terrain_path;
    terrain_elev_ = std::make_shared<const TerrainElevation>(std::move(new_terrain));
    min_terrain_z_ = new_min_z;
    max_terrain_z_ = new_max_z;
  }
}

void LocalizerNode::reloadMapFromConfig() {
  // Bump generation first so any in-flight match thread knows its result is stale, then join it.
  std::string prev_prior_path;
  bool had_locked_pose = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    ++match_gen_;
    prev_prior_path = prior_pcd_path_;
    had_locked_pose = has_odom_ && startup_match_done_;
  }
  {
    std::lock_guard<std::mutex> tlk(match_thread_mtx_);
    if (match_thread_.joinable()) match_thread_.join();
  }
  loadNavigationConfig(config_path_);
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    ++match_gen_;
    const bool same_map = !prev_prior_path.empty() && prev_prior_path == prior_pcd_path_;
    startup_match_done_ = same_map && had_locked_pose;
    pending_candidate_ = PendingCandidate{};
    reloc_confirm_ = PendingRelocConfirm{};
    last_startup_attempt_s_ = -1e9;
    last_continuous_match_s_ = -1e9;
    last_soft_match_ = MatchResult{};
    mid_match_reloc_.reset();
    if (!same_map) {
      has_first_sensor_steady_ = has_odom_;
      first_sensor_steady_ = std::chrono::steady_clock::now();
    }
    if (has_odom_) {
      if (!same_map || !had_locked_pose) {
        applyMapBodyPose(spawn_x_, spawn_y_, spawn_yaw_, /*anchor_z=*/true, nullptr, nullptr,
                         /*is_discrete_snap=*/true);
      } else if (use_prior_terrain_map_ && terrain_elev_ && terrain_elev_->valid()) {
        // Same-map hot reload: still self-heal any drifted bad Z without moving XY/yaw.
        const double cur_x = last_T_map_body_.translation().x();
        const double cur_y = last_T_map_body_.translation().y();
        const double cur_z = last_T_map_body_.translation().z();
        const double desired_z = targetAnchorZ(cur_x, cur_y, true);
        if (std::abs(desired_z - cur_z) > 0.25) {
          applyMapBodyPose(cur_x, cur_y, yawOf(last_T_map_body_.linear()), /*anchor_z=*/true,
                           nullptr, nullptr, /*is_discrete_snap=*/true);
        }
      }
    } else {
      T_map_odom_ = Eigen::Isometry3d::Identity();
      T_map_odom_.linear() = Eigen::AngleAxisd(spawn_yaw_, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      T_map_odom_.translation() =
          Eigen::Vector3d(spawn_x_, spawn_y_, targetAnchorZ(spawn_x_, spawn_y_, use_prior_terrain_map_));
      last_T_map_body_ = T_map_odom_;
    }
    loc_mode_str_ = (use_prior_terrain_map_ && match_on_startup_ && cached_has_prior_.load())
                        ? "WAIT_STARTUP_MATCH"
                        : "PURE_LIO";
    loc_detail_str_ = "reloaded map & spawn from config";
  }
  syncAutoMapperConfig();
  publishHealth();
  RCLCPP_INFO(get_logger(),
              "Hot-reloaded map config (prior=%zu pts, path=%s, spawn=[%.2f,%.2f,%.2f], use_prior=%d)",
              cached_prior_pts_.load(), prior_pcd_path_.c_str(), spawn_x_, spawn_y_, spawn_yaw_,
              use_prior_terrain_map_);
}

bool LocalizerNode::lookupImuFromBody() {
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (has_body_extrinsic_) return true;
    if (sensor_frame_ == body_frame_) {
      T_sensor_body_ = Eigen::Isometry3d::Identity();
      has_body_extrinsic_ = true;
      return true;
    }
  }
  try {
    const auto tf = tf_buffer_->lookupTransform(sensor_frame_, body_frame_, tf2::TimePointZero);
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.translation() = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y,
                                      tf.transform.translation.z);
    Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                         tf.transform.rotation.y, tf.transform.rotation.z);
    if (q.norm() > 1e-6) T.linear() = q.normalized().toRotationMatrix();
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (has_body_extrinsic_) return true;
    T_sensor_body_ = T;
    has_body_extrinsic_ = true;
    if (has_odom_) {
      // Late /tf_static arrival after initial ZLIO frames: re-anchor T_map_odom_ cleanly with the
      // true sensor->body extrinsic so a 180deg yaw / -15deg pitch offset never flips map pose!
      const Eigen::Isometry3d T_odom_body_new = last_T_odom_sensor_ * T_sensor_body_;
      last_T_odom_body_ = T_odom_body_new;
      const bool still_at_spawn =
          !startup_match_done_ && (last_T_odom_sensor_.translation().norm() < 0.15);
      if (still_at_spawn) {
        applyMapBodyPose(spawn_x_, spawn_y_, spawn_yaw_, /*anchor_z=*/true, &T_odom_body_new);
      } else {
        const double target_x = last_T_map_body_.translation().x();
        const double target_y = last_T_map_body_.translation().y();
        const double target_z = (use_prior_terrain_map_ && terrain_elev_ && terrain_elev_->valid())
                                    ? targetAnchorZ(target_x, target_y, true)
                                    : last_T_map_body_.translation().z();
        const double target_yaw = yawOf(last_T_map_body_.linear());
        const double odom_yaw = yawOf(T_odom_body_new.linear());
        const double dyaw = wrapAngle(target_yaw - odom_yaw);
        Eigen::Isometry3d Rz = Eigen::Isometry3d::Identity();
        Rz.linear() = Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        T_map_odom_ = Rz;
        T_map_odom_.translation() =
            Eigen::Vector3d(target_x, target_y, target_z) - Rz.linear() * T_odom_body_new.translation();
        last_T_map_body_ = T_map_odom_ * T_odom_body_new;
      }
      accum_frames_.clear();
      ++match_gen_;
      RCLCPP_INFO(get_logger(),
                  "Resolved late TF %s <- %s; re-anchored map->%s cleanly (at_spawn=%d)",
                  sensor_frame_.c_str(), body_frame_.c_str(), odom_frame_.c_str(), still_at_spawn);
    }
    return true;
  } catch (const tf2::TransformException&) {
    return false;
  }
}

void LocalizerNode::onFrontendSession(localization_interfaces::msg::FrontendSession::ConstSharedPtr msg) {
  bool need_health_pub = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (msg->failed) {
      frontend_failed_ = true;
      loc_mode_str_ = "FRONTEND_FAILED";
      loc_detail_str_ = "ZLIO frontend reported fatal failure";
      need_health_pub = true;
      RCLCPP_ERROR(get_logger(), "ZLIO frontend reported failed=true (instance=%lu, epoch=%lu)",
                   msg->instance_id, msg->epoch);
    }
    if (!has_instance_) {
      current_instance_id_ = msg->instance_id;
      current_epoch_ = msg->epoch;
      has_instance_ = true;
      has_epoch_ = true;
      if (!msg->failed) frontend_failed_ = false;
    } else if (msg->instance_id != current_instance_id_) {
      // New frontend process / replay instance: reset monotonic stamp gate & accumulators cleanly.
      current_instance_id_ = msg->instance_id;
      current_epoch_ = msg->epoch;
      has_epoch_ = true;
      frontend_failed_ = msg->failed;
      has_published_stamp_ = false;
      last_published_stamp_ns_ = 0;
      last_accum_stamp_s_ = -1e9;
      last_startup_attempt_s_ = -1e9;
      last_continuous_match_s_ = -1e9;
      accum_frames_.clear();
      reloc_confirm_ = PendingRelocConfirm{};
      ++match_gen_;
      mid_match_reloc_.reset();
      if (has_odom_) pending_epoch_reanchor_ = true;
      need_health_pub = true;
      RCLCPP_WARN(get_logger(), "Frontend instance changed -> reset stamp gate & scheduled re-anchor (epoch=%lu)",
                  msg->epoch);
    } else if (has_epoch_ && msg->epoch < current_epoch_) {
      // Ignore stale FrontendSession from an earlier epoch of the same instance.
      return;
    } else {
      if (has_epoch_ && msg->epoch > current_epoch_) {
        // ZLIO performed an autonomous reset -> mark pending seamless 4-DOF re-anchor at last valid map pose!
        pending_epoch_reanchor_ = has_odom_;
        accum_frames_.clear();
        reloc_confirm_ = PendingRelocConfirm{};
        ++match_gen_;
        if (!msg->failed) frontend_failed_ = false;
        if (has_odom_) {
          const double ref_stamp_s =
              (last_valid_stamp_s_ > 0.0) ? last_valid_stamp_s_
                                          : (last_accum_stamp_s_ > -1e8 ? last_accum_stamp_s_ : 0.0);
          mid_match_reloc_.onEpochReset(ref_stamp_s);
        }
        need_health_pub = true;
        RCLCPP_WARN(get_logger(), "ZLIO epoch changed %lu -> %lu; scheduling seamless re-anchor at last map pose",
                    current_epoch_, msg->epoch);
      }
      current_epoch_ = msg->epoch;
      has_epoch_ = true;
    }
  }
  if (need_health_pub) publishHealth();
}

void LocalizerNode::onFrontendOdometry(localization_interfaces::msg::FrontendOdometry::ConstSharedPtr msg) {
  lookupImuFromBody();
  const Eigen::Isometry3d T_odom_sensor = isoFromPoseMsg(msg->odometry.pose.pose);
  bool allow_unused = false;
  const double fe_lidar_age = std::isfinite(msg->lidar_age_s)
                                  ? std::max(0.0, static_cast<double>(msg->lidar_age_s))
                                  : 0.0;
  const uint8_t fe_track_state = msg->tracking_state;
  publishPoseAndTf(msg->instance_id, msg->epoch, msg->odometry, T_odom_sensor, allow_unused,
                   &fe_lidar_age, &fe_track_state);
}

bool LocalizerNode::publishPoseAndTf(uint64_t instance_id,
                                     uint64_t epoch,
                                     const nav_msgs::msg::Odometry& odom_msg,
                                     const Eigen::Isometry3d& T_odom_sensor,
                                     bool& allow_frame_processing,
                                     const double* frontend_lidar_age_s,
                                     const uint8_t* frontend_tracking_state) {
  allow_frame_processing = false;
  if (!T_odom_sensor.translation().allFinite() || !T_odom_sensor.linear().allFinite()) {
    return false;
  }
  const int64_t stamp_ns = rclcpp::Time(odom_msg.header.stamp).nanoseconds();
  const double stamp_s = rclcpp::Time(odom_msg.header.stamp).seconds();
  static constexpr int64_t kClockResetBackwardNs = 500000000LL;  // 0.5s backward jump => sim/bag clock reset
  Eigen::Isometry3d T_map_odom_snap;
  Eigen::Isometry3d T_sensor_body_snap;
  Eigen::Isometry3d T_odom_body;
  Eigen::Isometry3d T_map_body;
  bool publish_health_now = false;
  localization_interfaces::msg::LocalizationHealth health_msg;

  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    const auto now_steady = std::chrono::steady_clock::now();
    const bool new_instance = has_instance_ && (instance_id != current_instance_id_);
    const bool clock_rewound =
        has_published_stamp_ && (stamp_ns > 0) && (last_published_stamp_ns_ - stamp_ns > kClockResetBackwardNs);

    if (new_instance || clock_rewound) {
      // Explicit clock/session reset: clear monotonic stamp gate so publications never wedge on replay/reset.
      has_published_stamp_ = false;
      last_published_stamp_ns_ = 0;
      last_accum_stamp_s_ = -1e9;
      last_startup_attempt_s_ = -1e9;
      last_continuous_match_s_ = -1e9;
      accum_frames_.clear();
      reloc_confirm_ = PendingRelocConfirm{};
      current_instance_id_ = instance_id;
      has_instance_ = true;
      current_epoch_ = epoch;
      has_epoch_ = true;
      frontend_failed_ = false;
      in_lidar_blackout_ = false;
      blackout_max_lidar_age_s_ = 0.0;
      ++match_gen_;
      mid_match_reloc_.reset();
      if (has_odom_) pending_epoch_reanchor_ = true;
      RCLCPP_WARN(get_logger(), "Clock/instance reset detected (stamp_ns=%ld, epoch=%lu); resetting stamp gate",
                  static_cast<long>(stamp_ns), epoch);
    } else {
      if (!has_instance_) {
        current_instance_id_ = instance_id;
        has_instance_ = true;
      }
      if (!has_epoch_) {
        current_epoch_ = epoch;
        has_epoch_ = true;
      } else if (epoch < current_epoch_) {
        // Stale old-epoch frame/odom: must NEVER consume pending_epoch_reanchor_ or overwrite state!
        return false;
      } else if (epoch > current_epoch_) {
        current_epoch_ = epoch;
        frontend_failed_ = false;
        pending_epoch_reanchor_ = has_odom_;
        accum_frames_.clear();
        reloc_confirm_ = PendingRelocConfirm{};
        ++match_gen_;
        if (has_odom_) {
          mid_match_reloc_.onEpochReset(stamp_s);
        }
        RCLCPP_WARN(get_logger(), "ZLIO epoch advanced -> scheduling seamless re-anchor (epoch=%lu)", epoch);
      }

      // Reject out-of-order / old timestamp BEFORE consuming pending_epoch_reanchor_ or mutating poses!
      if (has_published_stamp_ && !(stamp_ns == 0 && last_published_stamp_ns_ == 0) &&
          stamp_ns <= last_published_stamp_ns_) {
        // Only allow frame accumulation/matching in steady state (!pending_epoch_reanchor_) for normal
        // same-epoch 10Hz scan-end FrontendFrame lagging slightly behind 200Hz FrontendOdometry.
        allow_frame_processing = has_odom_ && !pending_epoch_reanchor_;
        return false;
      }
    }

    T_sensor_body_snap = T_sensor_body_;
    T_odom_body = T_odom_sensor * T_sensor_body_snap;
    if (!has_odom_) {
      // Anchor initial odom pose to (spawn_x_, spawn_y_, terrain_ground_z + body_height_m_, spawn_yaw_)
      const double odom_yaw = yawOf(T_odom_body.linear());
      const double dyaw = wrapAngle(spawn_yaw_ - odom_yaw);
      Eigen::Isometry3d Rz = Eigen::Isometry3d::Identity();
      Rz.linear() = Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const double target_z = targetAnchorZ(spawn_x_, spawn_y_, use_prior_terrain_map_);
      T_map_odom_ = Rz;
      T_map_odom_.translation() =
          Eigen::Vector3d(spawn_x_, spawn_y_, target_z) - Rz.linear() * T_odom_body.translation();
      has_odom_ = true;
      frontend_failed_ = false;
      pending_epoch_reanchor_ = false;
      has_first_sensor_steady_ = true;
      first_sensor_steady_ = now_steady;
      loc_mode_str_ = (use_prior_terrain_map_ && match_on_startup_ && cached_has_prior_.load())
                          ? "WAIT_STARTUP_MATCH"
                          : "PURE_LIO";
      loc_detail_str_ = "ZLIO active";
    } else if (pending_epoch_reanchor_) {
      // Apply seamless 4-DOF (yaw + translation) re-anchor ONLY on an accepted post-reset frame/odom
      // so transient roll/pitch tilt during a fuse/reset is NEVER baked into map -> lio_odom!
      // When prior terrain elevation is active, anchor Z to terrain ground + body_height_m_ so a
      // pre-reset ZLIO vertical blow-up is never permanently frozen into T_map_odom_.
      const double target_x = last_T_map_body_.translation().x();
      const double target_y = last_T_map_body_.translation().y();
      const double target_z = (use_prior_terrain_map_ && terrain_elev_ && terrain_elev_->valid())
                                  ? targetAnchorZ(target_x, target_y, true)
                                  : last_T_map_body_.translation().z();
      const double target_yaw = yawOf(last_T_map_body_.linear());
      const double odom_yaw = yawOf(T_odom_body.linear());
      const double dyaw = wrapAngle(target_yaw - odom_yaw);
      Eigen::Isometry3d Rz = Eigen::Isometry3d::Identity();
      Rz.linear() = Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      T_map_odom_ = Rz;
      T_map_odom_.translation() =
          Eigen::Vector3d(target_x, target_y, target_z) - Rz.linear() * T_odom_body.translation();
      pending_epoch_reanchor_ = false;
      accum_frames_.clear();
      RCLCPP_INFO(get_logger(),
                  "Applied seamless 4-DOF ZLIO epoch re-anchor (xy=[%.2f,%.2f], z=%.3f)",
                  target_x, target_y, target_z);
    }

    last_published_stamp_ns_ = stamp_ns;
    has_published_stamp_ = true;
    if (std::isfinite(stamp_s) && stamp_s > 0.0) last_valid_stamp_s_ = stamp_s;
    last_T_odom_sensor_ = T_odom_sensor;
    last_T_odom_body_ = T_odom_body;
    T_map_odom_snap = T_map_odom_;
    T_map_body = T_map_odom_snap * T_odom_body;
    last_T_map_body_ = T_map_body;
    last_sensor_steady_ = now_steady;
    has_sensor_steady_ = true;

    if (frontend_lidar_age_s) {
      zlio_lidar_age_s_ = *frontend_lidar_age_s;
    }
    if (frontend_tracking_state) {
      zlio_tracking_state_ = *frontend_tracking_state;
    }

    // Track LiDAR blackout entry/exit for Decision A1 immediate post-blackout relocalization:
    const double eff_lidar_age_s = computeLidarAgeLocked(now_steady);
    if (eff_lidar_age_s > 0.25) {
      if (!in_lidar_blackout_) {
        in_lidar_blackout_ = true;
        blackout_start_steady_ = now_steady;
        pre_blackout_pose_map_ = T_map_body;
        blackout_max_lidar_age_s_ = eff_lidar_age_s;
      } else {
        blackout_max_lidar_age_s_ = std::max(blackout_max_lidar_age_s_, eff_lidar_age_s);
      }
    } else if (in_lidar_blackout_ && eff_lidar_age_s < 0.15) {
      const double steady_dur =
          std::chrono::duration<double>(now_steady - blackout_start_steady_).count();
      const double blackout_dur = std::max(blackout_max_lidar_age_s_, steady_dur);
      in_lidar_blackout_ = false;
      blackout_max_lidar_age_s_ = 0.0;
      if (blackout_dur > 0.50 && use_prior_terrain_map_ &&
          cached_has_prior_.load(std::memory_order_relaxed) && !pause_match_update_) {
        mid_match_reloc_.onBlackoutReturn(stamp_s, blackout_dur);
        RCLCPP_WARN(get_logger(),
                    "LiDAR returned after %.2fs blackout -> armed immediate relocalization "
                    "(pre-blackout=[%.2f, %.2f])",
                    blackout_dur, pre_blackout_pose_map_.translation().x(),
                    pre_blackout_pose_map_.translation().y());
      }
    }

    health_msg = buildHealthMsgLocked(now_steady);
    if (health_msg.health_mode != last_published_health_mode_ ||
        health_msg.map_epoch != last_published_map_epoch_) {
      last_published_health_mode_ = health_msg.health_mode;
      last_published_map_epoch_ = health_msg.map_epoch;
      publish_health_now = true;
    }
    allow_frame_processing = true;
  }

  // Publish both dynamic TF edges atomically with the same timestamp
  std::vector<geometry_msgs::msg::TransformStamped> tfs;
  tfs.reserve(2);
  tfs.push_back(makeTf(odom_msg.header.stamp, map_frame_, odom_frame_, T_map_odom_snap));
  tfs.push_back(makeTf(odom_msg.header.stamp, odom_frame_, body_frame_, T_odom_body));
  tf_broadcaster_->sendTransform(tfs);

  auto out = std::make_unique<nav_msgs::msg::Odometry>(odom_msg);
  out->header.frame_id = map_frame_;
  out->child_frame_id = body_frame_;
  out->pose.pose.position.x = T_map_body.translation().x();
  out->pose.pose.position.y = T_map_body.translation().y();
  out->pose.pose.position.z = T_map_body.translation().z();
  const Eigen::Quaterniond q(T_map_body.linear());
  out->pose.pose.orientation.x = q.x();
  out->pose.pose.orientation.y = q.y();
  out->pose.pose.orientation.z = q.z();
  out->pose.pose.orientation.w = q.w();

  // Rigid-body lever-arm twist transform from sensor_frame (mid360_imu_link) into body_frame (gimbal_nav):
  // v_body = R_body_sensor * (v_sensor + w_sensor x r_sensor_to_body)
  const Eigen::Matrix3d R_body_sensor = T_sensor_body_snap.linear().transpose();
  const Eigen::Vector3d v_sensor(odom_msg.twist.twist.linear.x, odom_msg.twist.twist.linear.y,
                                 odom_msg.twist.twist.linear.z);
  const Eigen::Vector3d w_sensor(odom_msg.twist.twist.angular.x, odom_msg.twist.twist.angular.y,
                                 odom_msg.twist.twist.angular.z);
  const Eigen::Vector3d v_body =
      R_body_sensor * (v_sensor + w_sensor.cross(T_sensor_body_snap.translation()));
  const Eigen::Vector3d w_body = R_body_sensor * w_sensor;
  out->twist.twist.linear.x = v_body.x();
  out->twist.twist.linear.y = v_body.y();
  out->twist.twist.linear.z = v_body.z();
  out->twist.twist.angular.x = w_body.x();
  out->twist.twist.angular.y = w_body.y();
  out->twist.twist.angular.z = w_body.z();
  odom_pub_->publish(std::move(out));
  if (publish_health_now) {
    health_pub_->publish(health_msg);
  }
  return true;
}

PointList LocalizerNode::buildAccumulatedLeveledCloud(const Eigen::Isometry3d& T_odom_body_latest,
                                                      double latest_stamp_s) const {
  // Combine recent causal frames in latest leveled body frame (roll/pitch removed, yaw = 0 in body frame)
  const double body_yaw = yawOf(T_odom_body_latest.linear());
  Eigen::Isometry3d T_odom_leveled = Eigen::Isometry3d::Identity();
  T_odom_leveled.translation() = T_odom_body_latest.translation();
  T_odom_leveled.linear() = Eigen::AngleAxisd(body_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Isometry3d T_leveled_odom = T_odom_leveled.inverse();

  PointList merged;
  for (const auto& f : accum_frames_) {
    if (latest_stamp_s - f.stamp_s > accum_window_s_ + 0.05) continue;
    const Eigen::Isometry3d T_rel = T_leveled_odom * f.T_odom_sensor;
    const Eigen::Matrix3f R = T_rel.linear().cast<float>();
    const Eigen::Vector3f t = T_rel.translation().cast<float>();
    for (const auto& p : f.points_sensor) {
      merged.push_back(R * p + t);
    }
  }
  return merged;
}

void LocalizerNode::onFrontendFrame(localization_interfaces::msg::FrontendFrame::ConstSharedPtr msg) {
  lookupImuFromBody();
  const Eigen::Isometry3d T_odom_sensor = isoFromPoseMsg(msg->odometry.pose.pose);
  bool allow_frame = false;
  publishPoseAndTf(msg->instance_id, msg->epoch, msg->odometry, T_odom_sensor, allow_frame);
  if (!allow_frame) return;

  const double stamp_s = rclcpp::Time(msg->odometry.header.stamp).seconds();
  PointList pts_sensor = decodeCloudXYZ(msg->cloud);
  if (pts_sensor.empty()) return;

  bool do_startup = false;
  bool do_mid_reloc = false;
  bool do_continuous = false;
  bool apply_soft_pull = false;
  bool use_prior_snap = false;
  uint64_t gen_snap = 0;
  uint64_t epoch_snap = 0;
  uint64_t inst_snap = 0;
  double sp_x_snap = 0.0, sp_y_snap = 0.0, sp_yaw_snap = 0.0;
  double reloc_hx = 0.0, reloc_hy = 0.0, reloc_hyaw = 0.0;
  float reloc_radius_m = 4.0f;
  std::string reloc_reason;
  double body_h_snap = 0.05;
  Eigen::Isometry3d T_odom_body_latest;
  Eigen::Isometry3d T_map_body_latest;
  PointList leveled_cloud;
  Eigen::Isometry3d T_map_sensor;

  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    const auto now_steady = std::chrono::steady_clock::now();
    // Update valid LiDAR frame freshness clock (distinguishing real valid scans from 0-match occluded frames;
    // synthetic test frames with sequence==0 and non-empty cloud are treated as valid).
    const bool frame_is_valid_lidar =
        msg->lidar_updated || msg->matches > 0 || (msg->sequence == 0 && !pts_sensor.empty());
    if (frame_is_valid_lidar) {
      if (in_lidar_blackout_) {
        const double steady_dur =
            std::chrono::duration<double>(now_steady - blackout_start_steady_).count();
        const double blackout_dur = std::max(blackout_max_lidar_age_s_, steady_dur);
        in_lidar_blackout_ = false;
        blackout_max_lidar_age_s_ = 0.0;
        if (blackout_dur > 0.50 && use_prior_terrain_map_ &&
            cached_has_prior_.load(std::memory_order_relaxed) && !pause_match_update_) {
          mid_match_reloc_.onBlackoutReturn(stamp_s, blackout_dur);
        }
      }
      last_lidar_frame_steady_ = now_steady;
      has_lidar_frame_steady_ = true;
      zlio_lidar_age_s_ = 0.0;
      if (zlio_tracking_state_ != 0) zlio_tracking_state_ = 0;
    }

    if (last_accum_stamp_s_ > -1e8 && stamp_s <= last_accum_stamp_s_) {
      // Out-of-order stale frame inside same epoch: do not corrupt frame accumulator or map!
      return;
    }
    last_accum_stamp_s_ = stamp_s;
    accum_frames_.push_back({stamp_s, T_odom_sensor, pts_sensor});
    while (static_cast<int>(accum_frames_.size()) > std::max(1, max_accum_frames_) ||
           (accum_frames_.size() > 1 && stamp_s - accum_frames_.front().stamp_s > accum_window_s_)) {
      accum_frames_.pop_front();
    }

    T_odom_body_latest = T_odom_sensor * T_sensor_body_;
    T_map_body_latest = T_map_odom_ * T_odom_body_latest;
    T_map_sensor = T_map_odom_ * T_odom_sensor;
    use_prior_snap = use_prior_terrain_map_;
    gen_snap = match_gen_;
    epoch_snap = current_epoch_;
    inst_snap = current_instance_id_;
    sp_x_snap = spawn_x_;
    sp_y_snap = spawn_y_;
    sp_yaw_snap = spawn_yaw_;
    body_h_snap = body_height_m_;

    const bool has_prior = cached_has_prior_.load(std::memory_order_relaxed);
    const bool in_match_ready = use_prior_terrain_map_ && has_prior &&
                                (!match_on_startup_ || startup_match_done_) &&
                                !pause_match_update_ && !match_busy_.load();
    double trigger_radius_m = mid_match_reloc_.config().search_radius_m;
    if (use_prior_terrain_map_ && has_prior && match_on_startup_ && !startup_match_done_ &&
        !match_busy_.load() && accum_frames_.size() >= 2 && (stamp_s - last_startup_attempt_s_ >= 2.0)) {
      do_startup = true;
      last_startup_attempt_s_ = stamp_s;
    } else if (in_match_ready && accum_frames_.size() >= 2 &&
               mid_match_reloc_.consumeTrigger(stamp_s, &reloc_reason, &trigger_radius_m)) {
      do_mid_reloc = true;
      reloc_hx = T_map_body_latest.translation().x();
      reloc_hy = T_map_body_latest.translation().y();
      reloc_hyaw = yawOf(T_map_body_latest.linear());
      reloc_radius_m = static_cast<float>(trigger_radius_m);
    } else if (in_match_ready && (continuous_match_correction_ || mid_match_reloc_.enabled()) &&
               (stamp_s - last_continuous_match_s_ >= continuous_period_s_)) {
      do_continuous = true;
      apply_soft_pull = continuous_match_correction_;
      last_continuous_match_s_ = stamp_s;
      leveled_cloud = buildAccumulatedLeveledCloud(T_odom_body_latest, stamp_s);
    }
  }

  // Always integrate into background power-safe auto-mappers (running = mapping!):
  // - auto_mapper_: low-band static walls (prior_low.pcd), excluding confirmed prior floors when prior is active
  // - full_mapper_: floor + walls + 250mm lintels (map_full.pcd) for custom/unfamiliar room terrain annotation
  {
    const float rel_min = cached_match_z_min_.load(std::memory_order_relaxed);
    const float rel_max = cached_match_z_max_.load(std::memory_order_relaxed);
    PointList pts_map_low;
    PointList pts_map_full;
    pts_map_low.reserve(pts_sensor.size());
    pts_map_full.reserve(pts_sensor.size());
    const Eigen::Matrix3f R = T_map_sensor.linear().cast<float>();
    const Eigen::Vector3f t = T_map_sensor.translation().cast<float>();
    std::shared_ptr<const TerrainElevation> terr_snap;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      terr_snap = terrain_elev_;
    }
    const float robot_floor_z = static_cast<float>(T_map_body_latest.translation().z() - body_h_snap);
    for (const auto& p : pts_sensor) {
      const Eigen::Vector3f pw = R * p + t;
      pts_map_full.push_back(pw);
      if (use_prior_snap && terr_snap && terr_snap->valid()) {
        if (terr_snap->isConfirmedFloorPoint(pw.x(), pw.y(), pw.z(), rel_min)) continue;
        float lz_min = 0.f, lz_max = 0.f;
        if (terr_snap->localBandAt(pw.x(), pw.y(), rel_min, rel_max, lz_min, lz_max)) {
          if (pw.z() < lz_min || pw.z() > lz_max) continue;
        }
      } else {
        if (pw.z() < robot_floor_z + rel_min || pw.z() > robot_floor_z + rel_max) continue;
      }
      pts_map_low.push_back(pw);
    }
    if (!pts_map_low.empty()) auto_mapper_.integrate(pts_map_low, t);
    if (!pts_map_full.empty()) full_mapper_.integrate(pts_map_full, t);
  }

  if (do_startup) {
    // Run heavy full-yaw sweep asynchronously so 200Hz TF publishing NEVER stalls!
    // Hint near current pose if robot already started moving under Decision A2 startup fail-op!
    double hx = sp_x_snap, hy = sp_y_snap, hyaw = sp_yaw_snap;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (has_odom_) {
        hx = last_T_map_body_.translation().x();
        hy = last_T_map_body_.translation().y();
        hyaw = yawOf(last_T_map_body_.linear());
      }
    }
    launchAsyncMatch(hx, hy, hyaw, MatchRequestKind::STARTUP_AUTO, /*full_yaw_sweep=*/true);
  } else if (do_mid_reloc) {
    RCLCPP_WARN(get_logger(),
                "MidMatchRelocalizer triggered (%s): launching async relocalization around (%.2f, %.2f, r=%.1fm)",
                reloc_reason.c_str(), reloc_hx, reloc_hy, reloc_radius_m);
    launchAsyncMatch(reloc_hx, reloc_hy, reloc_hyaw, MatchRequestKind::MID_MATCH_RELOC,
                     /*full_yaw_sweep=*/true, reloc_radius_m);
  } else if (do_continuous && !leveled_cloud.empty()) {
    MatchResult res;
    float warn_ratio = 0.35f;
    float z_min_override = -100.0f;
    float z_max_override = -100.0f;
    {
      std::lock_guard<std::mutex> mlk(matcher_mtx_);
      computeLocalMatchBand(T_map_body_latest.translation().x(),
                            T_map_body_latest.translation().y(),
                            use_prior_snap, z_min_override, z_max_override);
      res = matcher_.refineLocal(leveled_cloud, T_map_body_latest, -1.0, z_min_override, z_max_override);
      warn_ratio = matcher_.config().warn_inlier_ratio;
    }

    bool launch_post_reloc = false;
    double post_hx = 0.0, post_hy = 0.0, post_hyaw = 0.0;
    float post_radius_m = 4.0f;
    std::string post_reason;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      // Reject stale soft-match result if map/pose/epoch/instance changed while refineLocal ran.
      if (match_gen_ != gen_snap || current_epoch_ != epoch_snap || current_instance_id_ != inst_snap) {
        return;
      }

      const bool has_prior_now = cached_has_prior_.load(std::memory_order_relaxed);
      const bool is_red_or_zero =
          (res.confidence == MatchConfidence::RED) || (res.filtered_source_points < 15) ||
          (res.inlier_count < 20);
      const bool is_confirmed_green =
          (res.confidence == MatchConfidence::GREEN) && (res.inlier_count >= 35) && !res.degenerate_truncated;
      mid_match_reloc_.onSoftMatchObservation(
          stamp_s, is_red_or_zero, has_prior_now, pause_match_update_, is_confirmed_green);

      // Continuous 2Hz soft match ALWAYS updates last_soft_match_ cleanly and NEVER touches pending_candidate_!
      if (apply_soft_pull && continuous_match_correction_) {
        last_soft_match_ = res;
        if (res.inlier_ratio >= warn_ratio && res.inlier_count >= 20) {
          // Gentle soft pull-back clamped per step in XY, yaw, AND terrain-referenced Z
          // (tracks RMUC slopes/steps accurately while eliminating cumulative vertical LIO drift).
          const Eigen::Vector2d dxy =
              res.pose_map.translation().head<2>() - T_map_body_latest.translation().head<2>();
          const double dnorm = dxy.norm();
          const double scale =
              (dnorm > soft_max_trans_step_m_ && dnorm > 1e-6) ? (soft_max_trans_step_m_ / dnorm) : 1.0;
          const double dyaw_raw = wrapAngle(yawOf(res.pose_map.linear()) - yawOf(T_map_body_latest.linear()));
          const double dyaw = std::clamp(dyaw_raw, -soft_max_rot_step_rad_, soft_max_rot_step_rad_);

          const Eigen::Vector2d new_xy = T_map_body_latest.translation().head<2>() + dxy * scale;
          const double new_yaw = wrapAngle(yawOf(T_map_body_latest.linear()) + dyaw);
          const double applied_step = (new_xy - T_map_body_latest.translation().head<2>()).norm();
          // Tiny 2Hz soft pull-back (<0.05m) does NOT increment map_epoch_!
          const bool discrete = (applied_step >= 0.05);
          if (use_prior_terrain_map_ && terrain_elev_ && terrain_elev_->valid()) {
            const double cur_z = (T_map_odom_ * T_odom_body_latest).translation().z();
            const double desired_z = targetAnchorZ(new_xy.x(), new_xy.y(), true);
            const double dz = std::clamp(desired_z - cur_z, -soft_max_z_step_m_, soft_max_z_step_m_);
            const double new_z = cur_z + dz;
            applyMapBodyPose(new_xy.x(), new_xy.y(), new_yaw, /*anchor_z=*/false, &T_odom_body_latest,
                             &new_z, discrete);
          } else {
            applyMapBodyPose(new_xy.x(), new_xy.y(), new_yaw, /*anchor_z=*/false, &T_odom_body_latest,
                             nullptr, discrete);
          }
          loc_mode_str_ = "LOCKED_SOFT";
          loc_detail_str_ = res.summary;
        } else {
          // Guard against vertical ZLIO drift causing a 0-point low-band lockout even with
          // mid_match_relocalization OFF: gently relax Z toward terrain when <15 pts remain.
          if (use_prior_terrain_map_ && terrain_elev_ && terrain_elev_->valid() &&
              res.filtered_source_points < 15) {
            const double cur_x = T_map_body_latest.translation().x();
            const double cur_y = T_map_body_latest.translation().y();
            const double cur_z = (T_map_odom_ * T_odom_body_latest).translation().z();
            const double desired_z = targetAnchorZ(cur_x, cur_y, true);
            if (std::abs(desired_z - cur_z) > 0.25) {
              const double max_recover_step = std::max(soft_max_z_step_m_ * 5.0, 0.10);
              const double dz = std::clamp(desired_z - cur_z, -max_recover_step, max_recover_step);
              T_map_odom_.translation().z() += dz;
              last_T_map_body_ = T_map_odom_ * last_T_odom_body_;
            }
          }
          // Silently skip! NEVER freeze TF, NEVER enter LOST!
          loc_mode_str_ = "DEGRADED_LIO";
          loc_detail_str_ = "soft match skipped: " + res.summary;
        }
      }

      double post_rad = mid_match_reloc_.config().search_radius_m;
      if (use_prior_terrain_map_ && has_prior_now && (!match_on_startup_ || startup_match_done_) &&
          !pause_match_update_ && !match_busy_.load() && accum_frames_.size() >= 2 &&
          mid_match_reloc_.consumeTrigger(stamp_s, &post_reason, &post_rad)) {
        launch_post_reloc = true;
        post_hx = last_T_map_body_.translation().x();
        post_hy = last_T_map_body_.translation().y();
        post_hyaw = yawOf(last_T_map_body_.linear());
        post_radius_m = static_cast<float>(post_rad);
      }
    }
    if (launch_post_reloc) {
      RCLCPP_WARN(get_logger(),
                  "MidMatchRelocalizer triggered (%s): launching async relocalization around (%.2f, %.2f, r=%.1fm)",
                  post_reason.c_str(), post_hx, post_hy, post_radius_m);
      launchAsyncMatch(post_hx, post_hy, post_hyaw, MatchRequestKind::MID_MATCH_RELOC,
                       /*full_yaw_sweep=*/true, post_radius_m);
    }
  }
}

double LocalizerNode::targetAnchorZ(double x, double y, bool use_prior) const {
  if (!use_prior || !terrain_elev_ || !terrain_elev_->valid()) {
    return body_height_m_;
  }
  return terrain_elev_->groundZAt(x, y, min_terrain_z_) + body_height_m_;
}

void LocalizerNode::computeLocalMatchBand(double x, double y, bool use_prior,
                                          float& z_min_out, float& z_max_out) const {
  std::shared_ptr<const TerrainElevation> terr_snap;
  double fallback_z = 0.0;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    terr_snap = terrain_elev_;
    fallback_z = min_terrain_z_;
  }
  const auto& mc = matcher_.config();
  if (!use_prior || !terr_snap || !terr_snap->valid()) {
    z_min_out = mc.match_z_min_m;
    z_max_out = mc.match_z_max_m;
    return;
  }
  const float gz = static_cast<float>(terr_snap->groundZAt(x, y, fallback_z));
  z_min_out = gz + mc.match_z_min_m;
  z_max_out = gz + mc.match_z_max_m;
}

void LocalizerNode::applyMapBodyPose(double x, double y, double yaw, bool anchor_z,
                                     const Eigen::Isometry3d* ref_T_odom_body,
                                     const double* explicit_z,
                                     bool is_discrete_snap) {
  // Assumes state_mtx_ is locked.
  const Eigen::Isometry3d T_ob = ref_T_odom_body ? *ref_T_odom_body : last_T_odom_body_;
  const double odom_yaw = yawOf(T_ob.linear());
  const double dyaw = wrapAngle(yaw - odom_yaw);
  Eigen::Isometry3d Rz = Eigen::Isometry3d::Identity();
  Rz.linear() = Eigen::AngleAxisd(dyaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  double target_z = (T_map_odom_ * T_ob).translation().z();
  if (explicit_z && std::isfinite(*explicit_z)) {
    target_z = *explicit_z;
  } else if (anchor_z) {
    target_z = targetAnchorZ(x, y, use_prior_terrain_map_);
  }
  T_map_odom_ = Rz;
  T_map_odom_.translation() = Eigen::Vector3d(x, y, target_z) - Rz.linear() * T_ob.translation();
  last_T_map_body_ = T_map_odom_ * last_T_odom_body_;
  if (is_discrete_snap) {
    ++map_epoch_;
  }
}

void LocalizerNode::launchAsyncMatch(double hint_x, double hint_y, double hint_yaw,
                                     MatchRequestKind kind, bool full_yaw_sweep,
                                     float search_radius_override_m) {
  const bool is_manual =
      (kind == MatchRequestKind::MANUAL_CANDIDATE || kind == MatchRequestKind::MANUAL_AUTO);
  if (match_busy_.exchange(true)) {
    // Never silently drop operator manual match requests while a background match is busy:
    // queue the latest manual request so it executes immediately when the active worker finishes!
    if (is_manual) {
      std::lock_guard<std::mutex> lk(state_mtx_);
      queued_manual_match_ = QueuedMatchRequest{
          true, hint_x, hint_y, hint_yaw, kind, full_yaw_sweep, search_radius_override_m};
    }
    return;
  }
  std::lock_guard<std::mutex> tlk(match_thread_mtx_);
  if (match_thread_.joinable()) match_thread_.join();
  match_thread_ = std::thread([this, hint_x, hint_y, hint_yaw, kind, full_yaw_sweep,
                               search_radius_override_m]() {
    QueuedMatchRequest cur{
        true, hint_x, hint_y, hint_yaw, kind, full_yaw_sweep, search_radius_override_m};
    while (cur.valid) {
      try {
        runStartupOrManualMatch(cur.hint_x, cur.hint_y, cur.hint_yaw, cur.kind,
                                cur.full_yaw_sweep, cur.search_radius_override_m);
      } catch (...) {
      }
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (queued_manual_match_.valid) {
        cur = queued_manual_match_;
        queued_manual_match_.valid = false;
      } else {
        cur.valid = false;
      }
    }
    match_busy_.store(false);
  });
}

void LocalizerNode::runStartupOrManualMatch(double hint_x, double hint_y, double hint_yaw,
                                            MatchRequestKind kind, bool full_yaw_sweep,
                                            float search_radius_override_m) {
  PointList leveled_cloud;
  Eigen::Isometry3d T_odom_body_ref = Eigen::Isometry3d::Identity();
  uint64_t gen_snap = 0;
  uint64_t epoch_snap = 0;
  uint64_t inst_snap = 0;
  double cloud_stamp_s = 0.0;
  bool use_prior_snap = false;
  double anchor_z = body_height_m_;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (accum_frames_.empty()) return;
    if (kind == MatchRequestKind::MID_MATCH_RELOC && !mid_match_reloc_.enabled()) return;
    gen_snap = match_gen_;
    epoch_snap = current_epoch_;
    inst_snap = current_instance_id_;
    cloud_stamp_s = accum_frames_.back().stamp_s;
    use_prior_snap = use_prior_terrain_map_;
    T_odom_body_ref = last_T_odom_body_;
    anchor_z = targetAnchorZ(hint_x, hint_y, use_prior_snap);
    leveled_cloud = buildAccumulatedLeveledCloud(T_odom_body_ref, cloud_stamp_s);
  }
  Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
  hint.linear() = Eigen::AngleAxisd(hint_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  hint.translation() = Eigen::Vector3d(hint_x, hint_y, anchor_z);

  MatchResult res;
  double eff_radius_m = 2.5;
  {
    std::lock_guard<std::mutex> mlk(matcher_mtx_);
    eff_radius_m = (std::isfinite(search_radius_override_m) && search_radius_override_m > 0.0f)
                       ? static_cast<double>(search_radius_override_m)
                       : static_cast<double>(matcher_.config().search_radius_m);
    float z_min_override = -100.0f;
    float z_max_override = -100.0f;
    computeLocalMatchBand(hint_x, hint_y, use_prior_snap, z_min_override, z_max_override);
    res = matcher_.matchAroundHint(leveled_cloud, hint, full_yaw_sweep,
                                   z_min_override, z_max_override, search_radius_override_m);
  }

  // Enforce strict offset_from_hint_m gate before any auto-apply (never auto-apply outside search_radius + 0.6m!)
  const double max_allowed_offset_m = eff_radius_m + 0.60;
  const bool offset_out_of_bounds = (res.offset_from_hint_m > max_allowed_offset_m);
  if (offset_out_of_bounds && res.confidence == MatchConfidence::GREEN) {
    res.confidence = MatchConfidence::YELLOW;
    std::ostringstream oss;
    oss << "YELLOW inlier=" << static_cast<int>(res.inlier_ratio * 100.0) << "%"
        << " rmse=" << res.rmse_m << "m"
        << " pts=" << res.filtered_source_points
        << " inl=" << res.inlier_count
        << " (offset-out-of-bounds=" << std::fixed << std::setprecision(2)
        << res.offset_from_hint_m << "m>" << max_allowed_offset_m << "m)";
    res.summary = oss.str();
  }

  bool need_health_pub = false;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    if (match_gen_ != gen_snap || current_epoch_ != epoch_snap || current_instance_id_ != inst_snap) {
      RCLCPP_WARN(get_logger(), "Discarding stale async match result (gen/epoch/instance changed during ICP)");
      return;
    }

    if (kind == MatchRequestKind::MID_MATCH_RELOC) {
      // Re-check switch under lock: toggling OFF while in-flight guarantees zero side effects.
      if (!mid_match_reloc_.enabled() || !use_prior_terrain_map_ || pause_match_update_) {
        return;
      }
      if (res.confidence == MatchConfidence::GREEN && !offset_out_of_bounds) {
        const Eigen::Isometry3d cur_map_body_ref = T_map_odom_ * T_odom_body_ref;
        const double jump_m =
            (res.pose_map.translation().head<2>() - cur_map_body_ref.translation().head<2>()).norm();
        const bool ultra_high_fast_track =
            (jump_m <= 3.0) && (res.inlier_ratio >= 0.85) && (res.rmse_m <= 0.045) &&
            !res.degenerate_truncated && (res.inlier_count >= 60);
        bool approved = (jump_m <= 0.50) || ultra_high_fast_track;

        if (!approved) {
          // 2-of-2 temporal consistency gate for mid-match jumps > 0.50m:
          // require two consecutive GREEN matches agreeing within (0.30m, 12 deg) after odom propagation!
          const bool prev_valid =
              reloc_confirm_.valid && (reloc_confirm_.instance_id == inst_snap) &&
              (reloc_confirm_.epoch == epoch_snap) &&
              (std::abs(cloud_stamp_s - reloc_confirm_.stamp_s) <= 8.0);
          if (prev_valid) {
            const Eigen::Isometry3d T_rel_odom =
                reloc_confirm_.T_odom_body_ref.inverse() * T_odom_body_ref;
            const Eigen::Isometry3d T_pred_map = reloc_confirm_.T_map_body * T_rel_odom;
            const double dxy =
                (res.pose_map.translation().head<2>() - T_pred_map.translation().head<2>()).norm();
            const double dyaw =
                std::abs(wrapAngle(yawOf(res.pose_map.linear()) - yawOf(T_pred_map.linear())));
            if (dxy <= 0.30 && dyaw <= 12.0 * M_PI / 180.0) {
              approved = true;
            }
          }
          if (!approved) {
            reloc_confirm_.valid = true;
            reloc_confirm_.stamp_s = cloud_stamp_s;
            reloc_confirm_.instance_id = inst_snap;
            reloc_confirm_.epoch = epoch_snap;
            reloc_confirm_.T_map_body = res.pose_map;
            reloc_confirm_.T_odom_body_ref = T_odom_body_ref;
            mid_match_reloc_.armConfirmationFollowup(cloud_stamp_s, eff_radius_m);
            mid_match_reloc_.recordAttemptResult(false, "1/2 confirm pending: " + res.summary);
            RCLCPP_INFO(get_logger(),
                        "Mid-match reloc 1/2 candidate (jump=%.2fm); armed rapid 2/2 confirmation: %s",
                        jump_m, res.summary.c_str());
            return;
          }
        }

        reloc_confirm_ = PendingRelocConfirm{};
        applyMapBodyPose(res.pose_map.translation().x(), res.pose_map.translation().y(),
                         yawOf(res.pose_map.linear()), /*anchor_z=*/true, &T_odom_body_ref,
                         nullptr, /*is_discrete_snap=*/true);
        last_soft_match_ = res;
        pending_candidate_.valid = false;
        mid_match_reloc_.recordAttemptResult(true, res.summary);
        loc_mode_str_ = "LOCKED_RELOCALIZED";
        loc_detail_str_ = "mid-match relocalized: " + res.summary;
        need_health_pub = true;
        RCLCPP_INFO(get_logger(), "Mid-match global relocalization applied (jump=%.2fm): %s",
                    jump_m, res.summary.c_str());
      } else {
        // Non-GREEN or out-of-bounds mid-match reloc: clear 1/2 confirmation, never corrupt pose!
        reloc_confirm_ = PendingRelocConfirm{};
        mid_match_reloc_.recordAttemptResult(false, res.summary);
        RCLCPP_WARN(get_logger(),
                    "Mid-match relocalization %s (not GREEN); keeping current pose untouched",
                    res.summary.c_str());
      }
      if (need_health_pub) {
        // Publish outside state_mtx_ below.
      }
    } else {
      // Store immutable candidate snapshot completely isolated from 2Hz continuous soft pull-back!
      pending_candidate_.valid = true;
      pending_candidate_.result = res;
      pending_candidate_.T_odom_body_ref = T_odom_body_ref;
      pending_candidate_.epoch = epoch_snap;
      pending_candidate_.instance_id = inst_snap;
      pending_candidate_.stamp_s = cloud_stamp_s;

      const bool auto_apply =
          (kind == MatchRequestKind::STARTUP_AUTO || kind == MatchRequestKind::MANUAL_AUTO);
      if (auto_apply && res.confidence == MatchConfidence::GREEN && !offset_out_of_bounds) {
        applyMapBodyPose(res.pose_map.translation().x(), res.pose_map.translation().y(),
                         yawOf(res.pose_map.linear()), /*anchor_z=*/true, &T_odom_body_ref,
                         nullptr, /*is_discrete_snap=*/true);
        startup_match_done_ = true;
        pending_candidate_.valid = false;
        last_soft_match_ = res;
        reloc_confirm_ = PendingRelocConfirm{};
        mid_match_reloc_.reset();
        loc_mode_str_ = "LOCKED_MATCHED";
        loc_detail_str_ = "startup auto-applied: " + res.summary;
        need_health_pub = true;
        RCLCPP_INFO(get_logger(), "Startup/auto match applied: %s", res.summary.c_str());
      } else if (auto_apply) {
        // Decision A2 (Startup Never-Strike): keep spawn/LIO pose & retry every 2s without deadlocking!
        loc_mode_str_ = "STARTUP_UNLOC";
        loc_detail_str_ = "non-GREEN startup match (continuing on spawn+LIO; retrying): " + res.summary;
        need_health_pub = true;
        RCLCPP_WARN(get_logger(), "Startup/auto match %s (not GREEN); keeping pose & retrying",
                    res.summary.c_str());
      }
    }
  }
  if (need_health_pub) publishHealth();
}

void LocalizerNode::onTriggerMatch(const std_srvs::srv::Trigger::Request::SharedPtr,
                                   std_srvs::srv::Trigger::Response::SharedPtr res) {
  double hx = 0.0, hy = 0.0, hyaw = 0.0;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    hx = has_odom_ ? last_T_map_body_.translation().x() : spawn_x_;
    hy = has_odom_ ? last_T_map_body_.translation().y() : spawn_y_;
    hyaw = has_odom_ ? yawOf(last_T_map_body_.linear()) : spawn_yaw_;
  }
  runStartupOrManualMatch(hx, hy, hyaw, MatchRequestKind::MANUAL_CANDIDATE, /*full_yaw_sweep=*/true);
  std::lock_guard<std::mutex> lk(state_mtx_);
  res->success = true;
  res->message = pending_candidate_.valid ? pending_candidate_.result.summary : last_soft_match_.summary;
}

void LocalizerNode::onCommandJson(std_msgs::msg::String::ConstSharedPtr msg) {
  const std::string& js = msg->data;
  std::string action;
  if (!extractJsonString(js, "action", action)) return;

  if (action == "reset_spawn") {
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      ++match_gen_;
      pending_candidate_.valid = false;
      reloc_confirm_ = PendingRelocConfirm{};
      mid_match_reloc_.reset();
      applyMapBodyPose(spawn_x_, spawn_y_, spawn_yaw_, /*anchor_z=*/true, nullptr, nullptr,
                       /*is_discrete_snap=*/true);
      loc_mode_str_ = "PURE_LIO";
      loc_detail_str_ = "reset to spawn_pose_self";
    }
    publishHealth();
  } else if (action == "apply_pose") {
    double x = 0.0, y = 0.0, explicit_yaw = 0.0;
    const bool ok_x = extractJsonDouble(js, "x", x);
    const bool ok_y = extractJsonDouble(js, "y", y);
    if (!ok_x || !ok_y || !std::isfinite(x) || !std::isfinite(y) ||
        std::abs(x) > 1.0e4 || std::abs(y) > 1.0e4) {
      RCLCPP_WARN(get_logger(), "Ignoring apply_pose with missing/non-finite/out-of-range x or y");
      return;
    }
    const bool has_explicit_yaw = (js.find("\"yaw\"") != std::string::npos);
    if (has_explicit_yaw) {
      if (!extractJsonDouble(js, "yaw", explicit_yaw) || !std::isfinite(explicit_yaw)) {
        RCLCPP_WARN(get_logger(), "Ignoring apply_pose with non-finite yaw");
        return;
      }
    }
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      // Spin-safe: when "yaw" is omitted, atomically preserve live yawOf(last_T_map_body_), NEVER spawn_yaw_!
      const double yaw = has_explicit_yaw
                             ? explicit_yaw
                             : (has_odom_ ? yawOf(last_T_map_body_.linear()) : spawn_yaw_);
      ++match_gen_;
      pending_candidate_.valid = false;
      reloc_confirm_ = PendingRelocConfirm{};
      mid_match_reloc_.reset();
      applyMapBodyPose(x, y, yaw, /*anchor_z=*/true, nullptr, nullptr, /*is_discrete_snap=*/true);
      startup_match_done_ = true;
      loc_mode_str_ = "LOCKED_MANUAL";
      loc_detail_str_ = "pose applied by operator";
    }
    publishHealth();
  } else if (action == "apply_candidate") {
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      if (!pending_candidate_.valid || pending_candidate_.result.filtered_source_points == 0) {
        RCLCPP_WARN(get_logger(), "Ignoring apply_candidate: no isolated pending candidate available");
        return;
      }
      ++match_gen_;
      reloc_confirm_ = PendingRelocConfirm{};
      mid_match_reloc_.reset();
      const bool same_session = (pending_candidate_.epoch == current_epoch_) &&
                                (pending_candidate_.instance_id == current_instance_id_);
      const MatchResult cand_res = pending_candidate_.result;
      const Eigen::Isometry3d cand_ref = pending_candidate_.T_odom_body_ref;
      applyMapBodyPose(cand_res.pose_map.translation().x(),
                       cand_res.pose_map.translation().y(),
                       yawOf(cand_res.pose_map.linear()),
                       /*anchor_z=*/true,
                       same_session ? &cand_ref : nullptr,
                       nullptr,
                       /*is_discrete_snap=*/true);
      last_soft_match_ = cand_res;
      pending_candidate_.valid = false;
      startup_match_done_ = true;
      loc_mode_str_ = "LOCKED_MATCHED";
      loc_detail_str_ = "candidate approved: " + cand_res.summary;
    }
    publishHealth();
  } else if (action == "trigger_match") {
    double hx = 0.0, hy = 0.0, hyaw = 0.0;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      hx = has_odom_ ? last_T_map_body_.translation().x() : spawn_x_;
      hy = has_odom_ ? last_T_map_body_.translation().y() : spawn_y_;
      hyaw = has_odom_ ? yawOf(last_T_map_body_.linear()) : spawn_yaw_;
    }
    extractJsonDouble(js, "x", hx);
    extractJsonDouble(js, "y", hy);
    const bool has_yaw_hint = extractJsonDouble(js, "yaw", hyaw);
    bool auto_apply = false;
    extractJsonBool(js, "auto_apply", auto_apply);
    // Respect dragged/local yaw hint by defaulting full_yaw_sweep=false when "yaw" is supplied;
    // allow explicit JSON "full_yaw_sweep" override in either direction.
    bool full_yaw_sweep = !has_yaw_hint;
    extractJsonBool(js, "full_yaw_sweep", full_yaw_sweep);
    double radius_override = -1.0;
    extractJsonDouble(js, "search_radius_m", radius_override);
    launchAsyncMatch(hx, hy, hyaw,
                     auto_apply ? MatchRequestKind::MANUAL_AUTO : MatchRequestKind::MANUAL_CANDIDATE,
                     full_yaw_sweep, static_cast<float>(radius_override));
  } else if (action == "set_switches") {
    bool reset_origin = false;
    extractJsonBool(js, "reset_origin", reset_origin);
    bool switched_to_no_prior = false;
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      const bool prev_prior = use_prior_terrain_map_;
      extractJsonBool(js, "use_prior_terrain_map", use_prior_terrain_map_);
      extractJsonBool(js, "match_on_startup", match_on_startup_);
      extractJsonBool(js, "continuous_match_correction", continuous_match_correction_);
      bool mid_reloc_en = mid_match_reloc_.enabled();
      if (extractJsonBool(js, "mid_match_relocalization", mid_reloc_en)) {
        mid_match_reloc_.setEnabled(mid_reloc_en);
      }
      switched_to_no_prior = (prev_prior && !use_prior_terrain_map_);
      if (prev_prior != use_prior_terrain_map_ || reset_origin) {
        ++match_gen_;
        reloc_confirm_ = PendingRelocConfirm{};
        mid_match_reloc_.reset();
      }
      if (!use_prior_terrain_map_) {
        if (reset_origin || switched_to_no_prior) {
          spawn_x_ = 0.0;
          spawn_y_ = 0.0;
          spawn_yaw_ = 0.0;
          if (has_odom_) {
            // Re-anchor cleanly to flat z=0.0 + body_height_m_ so previous RMUC elevated deck Z never pollutes scans!
            applyMapBodyPose(0.0, 0.0, 0.0, /*anchor_z=*/true, nullptr, nullptr, /*is_discrete_snap=*/true);
          }
        }
        if (has_odom_) {
          loc_mode_str_ = "PURE_LIO";
          loc_detail_str_ = "pure LIO / unfamiliar-room mapping active";
        }
      }
    }
    {
      std::lock_guard<std::mutex> mlk(matcher_mtx_);
      double zmin = matcher_.config().match_z_min_m;
      double zmax = matcher_.config().match_z_max_m;
      bool z_changed = extractJsonDouble(js, "match_z_min_m", zmin) |
                       extractJsonDouble(js, "match_z_max_m", zmax);
      if (z_changed && zmin < zmax) {
        auto mc = matcher_.config();
        mc.match_z_min_m = static_cast<float>(zmin);
        mc.match_z_max_m = static_cast<float>(zmax);
        matcher_.setConfig(mc);
        reloadPriorLocked();
      }
    }
    if (reset_origin || switched_to_no_prior) {
      auto_mapper_.clear();
      full_mapper_.clear();
    }
    syncAutoMapperConfig();
    publishHealth();
  } else if (action == "reload_map") {
    reloadMapFromConfig();
  } else if (action == "reset_zero") {
    {
      std::lock_guard<std::mutex> lk(state_mtx_);
      ++match_gen_;
      pending_candidate_.valid = false;
      reloc_confirm_ = PendingRelocConfirm{};
      mid_match_reloc_.reset();
      spawn_x_ = 0.0;
      spawn_y_ = 0.0;
      spawn_yaw_ = 0.0;
      if (has_odom_) {
        applyMapBodyPose(0.0, 0.0, 0.0, /*anchor_z=*/true, nullptr, nullptr, /*is_discrete_snap=*/true);
      }
      loc_mode_str_ = "PURE_LIO";
      loc_detail_str_ = "re-anchored to (0, 0, z=0) & cleared auto_map";
    }
    auto_mapper_.clear();
    full_mapper_.clear();
    syncAutoMapperConfig();
    publishHealth();
  } else if (action == "set_quick_params") {
    {
      std::lock_guard<std::mutex> mlk(matcher_mtx_);
      double zmin = matcher_.config().match_z_min_m;
      double zmax = matcher_.config().match_z_max_m;
      bool z_changed = extractJsonDouble(js, "match_z_min_m", zmin) |
                       extractJsonDouble(js, "match_z_max_m", zmax);
      if (z_changed && zmin < zmax && zmax >= 0.15 && zmax <= 3.0) {
        auto mc = matcher_.config();
        mc.match_z_min_m = static_cast<float>(zmin);
        mc.match_z_max_m = static_cast<float>(zmax);
        matcher_.setConfig(mc);
        reloadPriorLocked();
        RCLCPP_INFO(get_logger(), "Live updated match_z_max_m -> %.3fm (z_min=%.3fm)",
                    mc.match_z_max_m, mc.match_z_min_m);
      }
    }
    syncAutoMapperConfig();
  } else if (action == "flush_auto_map") {
    auto_mapper_.flushNow(nullptr);
    full_mapper_.flushNow(nullptr);
  } else if (action == "clear_auto_map") {
    auto_mapper_.clear();
    full_mapper_.clear();
    RCLCPP_INFO(get_logger(), "Cleared live auto_map & map_full voxels by operator request");
  }
}

double LocalizerNode::computeLidarAgeLocked(
    const std::chrono::steady_clock::time_point& now_steady,
    double* imu_age_out) const {
  // Assumes state_mtx_ is locked.
  const double imu_age_s =
      has_sensor_steady_
          ? std::max(0.0, std::chrono::duration<double>(now_steady - last_sensor_steady_).count())
          : 99.0;
  if (imu_age_out) *imu_age_out = imu_age_s;
  if (!has_odom_) return 99.0;
  const double age_from_zlio = std::max(0.0, zlio_lidar_age_s_) + imu_age_s;
  if (has_lidar_frame_steady_) {
    const double age_from_frame =
        std::max(0.0, std::chrono::duration<double>(now_steady - last_lidar_frame_steady_).count());
    return std::max(age_from_zlio, age_from_frame);
  }
  return age_from_zlio;
}

localization_interfaces::msg::LocalizationHealth LocalizerNode::buildHealthMsgLocked(
    const std::chrono::steady_clock::time_point& now_steady) {
  // Assumes state_mtx_ is locked.
  using Health = localization_interfaces::msg::LocalizationHealth;
  Health h;
  h.stamp = now();
  h.odom_instance_id = current_instance_id_;
  h.odom_epoch = current_epoch_;
  h.map_epoch = map_epoch_;

  const double lidar_age_s = computeLidarAgeLocked(now_steady);
  h.lidar_age_s = static_cast<float>(std::min(lidar_age_s, 999.0));

  const MatchResult& diag_match =
      (last_soft_match_.filtered_source_points > 0)
          ? last_soft_match_
          : (pending_candidate_.valid ? pending_candidate_.result : last_soft_match_);
  h.inlier_ratio = std::isfinite(diag_match.inlier_ratio)
                       ? static_cast<float>(std::clamp(diag_match.inlier_ratio, 0.0, 1.0))
                       : 0.0f;
  h.rmse_m = std::isfinite(diag_match.rmse_m)
                 ? static_cast<float>(std::clamp(diag_match.rmse_m, 0.0, 99.0))
                 : 99.0f;

  const bool has_prior = cached_has_prior_.load(std::memory_order_relaxed);
  const bool need_startup_match = use_prior_terrain_map_ && match_on_startup_ && has_prior;
  const bool startup_locked = !need_startup_match || startup_match_done_;

  if (frontend_failed_) {
    h.health_mode = Health::MODE_FRONTEND_FAILED;
    h.locked = false;
    h.diverged = true;
    h.recommended_max_vel_mps = 0.0f;
  } else if (!has_odom_) {
    h.health_mode = Health::MODE_STARTUP_UNLOC;
    h.locked = false;
    h.diverged = false;
    h.recommended_max_vel_mps = 1.4f;
  } else if (lidar_age_s > 1.5 || zlio_tracking_state_ == 2) {
    h.health_mode = Health::MODE_LIDAR_BLACKOUT;
    h.locked = startup_locked;
    h.diverged = true;
    h.recommended_max_vel_mps = 0.8f;
  } else if (lidar_age_s > 0.15 || zlio_tracking_state_ == 1) {
    h.health_mode = Health::MODE_COASTING_IMU;
    h.locked = startup_locked;
    h.diverged = false;
    h.recommended_max_vel_mps = 1.2f;
  } else if (need_startup_match && !startup_match_done_) {
    // Decision A2 (Startup Never-Strike): allow NavNode to operate on spawn_pose_self + LIO at 1.4 m/s
    // while background startup matching keeps trying every 2s until GREEN lock!
    h.health_mode = Health::MODE_STARTUP_UNLOC;
    h.locked = false;
    h.diverged = false;
    h.recommended_max_vel_mps = 1.4f;
    if (has_first_sensor_steady_ &&
        std::chrono::duration<double>(now_steady - first_sensor_steady_).count() >= 2.0 &&
        loc_mode_str_ == "WAIT_STARTUP_MATCH") {
      loc_mode_str_ = "STARTUP_UNLOC";
      loc_detail_str_ = "startup match pending >2.0s; operating on spawn+LIO (capped 1.4m/s)";
    }
  } else if (loc_mode_str_ == "DEGRADED_LIO" ||
             (use_prior_terrain_map_ && has_prior && continuous_match_correction_ &&
              last_soft_match_.filtered_source_points > 0 &&
              last_soft_match_.confidence == MatchConfidence::RED)) {
    h.health_mode = Health::MODE_DEGRADED_LIO;
    h.locked = true;
    h.diverged = (mid_match_reloc_.consecutiveRedCount() >= 3);
    h.recommended_max_vel_mps = 1.5f;
  } else {
    h.health_mode = Health::MODE_LOCKED;
    h.locked = true;
    h.diverged = false;
    h.recommended_max_vel_mps = 0.0f;  // unlimited
  }
  return h;
}

void LocalizerNode::publishHealth() {
  localization_interfaces::msg::LocalizationHealth h;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    const auto now_steady = std::chrono::steady_clock::now();
    // Also detect steady-clock blackout transition even if FrontendOdometry stopped arriving
    const double lidar_age_s = computeLidarAgeLocked(now_steady);
    if (has_odom_ && lidar_age_s > 0.25) {
      if (!in_lidar_blackout_) {
        in_lidar_blackout_ = true;
        blackout_start_steady_ = now_steady;
        pre_blackout_pose_map_ = last_T_map_body_;
        blackout_max_lidar_age_s_ = lidar_age_s;
      } else {
        blackout_max_lidar_age_s_ = std::max(blackout_max_lidar_age_s_, lidar_age_s);
      }
    }
    h = buildHealthMsgLocked(now_steady);
    last_published_health_mode_ = h.health_mode;
    last_published_map_epoch_ = h.map_epoch;
  }
  health_pub_->publish(h);
}

void LocalizerNode::publishStatusJson() {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);

  const float match_z_min_m = cached_match_z_min_.load(std::memory_order_relaxed);
  const float match_z_max_m = cached_match_z_max_.load(std::memory_order_relaxed);
  const size_t prior_pts = cached_prior_pts_.load(std::memory_order_relaxed);

  std::lock_guard<std::mutex> lk(state_mtx_);
  const auto now_steady = std::chrono::steady_clock::now();
  double imu_age_s = 99.0;
  const double lidar_age_s = computeLidarAgeLocked(now_steady, &imu_age_s);
  const auto health = buildHealthMsgLocked(now_steady);

  // Display pending candidate overlay when one is waiting for operator review; otherwise live 2Hz match!
  const MatchResult& shown_match =
      pending_candidate_.valid ? pending_candidate_.result : last_soft_match_;
  const std::string effective_mode_str = [&]() -> std::string {
    using H = localization_interfaces::msg::LocalizationHealth;
    if (health.health_mode == H::MODE_FRONTEND_FAILED) return "FRONTEND_FAILED";
    if (health.health_mode == H::MODE_LIDAR_BLACKOUT) return "LIDAR_BLACKOUT";
    if (health.health_mode == H::MODE_COASTING_IMU) return "COASTING_IMU";
    return loc_mode_str_;
  }();

  const double px = last_T_map_body_.translation().x();
  const double py = last_T_map_body_.translation().y();
  const double pz = last_T_map_body_.translation().z();
  const double pyaw = yawOf(last_T_map_body_.linear());

  os << "{"
     << "\"mode\":\"" << jsonEscape(effective_mode_str) << "\","
     << "\"detail\":\"" << jsonEscape(loc_detail_str_) << "\","
     << "\"health_mode\":" << static_cast<int>(health.health_mode) << ","
     << "\"locked\":" << (health.locked ? "true" : "false") << ","
     << "\"diverged\":" << (health.diverged ? "true" : "false") << ","
     << "\"map_epoch\":" << map_epoch_ << ","
     << "\"recommended_max_vel_mps\":" << health.recommended_max_vel_mps << ","
     << "\"sensor_age_s\":" << imu_age_s << ","
     << "\"imu_age_s\":" << imu_age_s << ","
     << "\"lidar_age_s\":" << lidar_age_s << ","
     << "\"has_odom\":" << (has_odom_ ? "true" : "false") << ","
     << "\"has_pending_candidate\":" << (pending_candidate_.valid ? "true" : "false") << ","
     << "\"pause_match_update\":" << (pause_match_update_ ? "true" : "false") << ","
     << "\"pose\":{\"x\":" << px << ",\"y\":" << py << ",\"z\":" << pz << ",\"yaw\":" << pyaw << "},"
     << "\"switches\":{"
     << "\"use_prior_terrain_map\":" << (use_prior_terrain_map_ ? "true" : "false") << ","
     << "\"match_on_startup\":" << (match_on_startup_ ? "true" : "false") << ","
     << "\"continuous_match_correction\":" << (continuous_match_correction_ ? "true" : "false") << ","
     << "\"mid_match_relocalization\":" << (mid_match_reloc_.enabled() ? "true" : "false")
     << "},"
     << "\"mid_match_reloc_triggers\":" << mid_match_reloc_.triggerCount() << ","
     << "\"mid_match_reloc_applied\":" << mid_match_reloc_.appliedCount() << ","
     << "\"mid_match_reloc_reason\":\"" << jsonEscape(mid_match_reloc_.lastReason()) << "\","
     << "\"prior_points\":" << prior_pts << ","
     << "\"loaded_prior_path\":\"" << jsonEscape(prior_pcd_path_) << "\","
     << "\"loaded_terrain_path\":\"" << jsonEscape(terrain_file_path_) << "\","
     << "\"match_z_min_m\":" << match_z_min_m << ","
     << "\"match_z_max_m\":" << match_z_max_m << ","
     << "\"auto_map_voxels\":" << auto_mapper_.voxelCount() << ","
     << "\"auto_map_full_voxels\":" << full_mapper_.voxelCount() << ","
     << "\"auto_map_flushes\":" << auto_mapper_.flushCount() << ","
     << "\"auto_map_full_flushes\":" << full_mapper_.flushCount() << ","
     << "\"auto_map_save_period_s\":" << auto_map_save_period_s_ << ","
     << "\"auto_map_path\":\"" << jsonEscape(auto_mapper_.outputPath()) << "\","
     << "\"auto_map_full_path\":\"" << jsonEscape(full_mapper_.outputPath()) << "\","
     << "\"match\":{"
     << "\"confidence\":\"" << confidenceName(shown_match.confidence) << "\","
     << "\"inlier_ratio\":" << shown_match.inlier_ratio << ","
     << "\"rmse_m\":" << shown_match.rmse_m << ","
     << "\"offset_m\":" << shown_match.offset_from_hint_m << ","
     << "\"filtered_pts\":" << shown_match.filtered_source_points << ","
     << "\"candidate_x\":" << shown_match.pose_map.translation().x() << ","
     << "\"candidate_y\":" << shown_match.pose_map.translation().y() << ","
     << "\"candidate_yaw\":" << yawOf(shown_match.pose_map.linear()) << ","
     << "\"summary\":\"" << jsonEscape(shown_match.summary) << "\","
     << "\"inliers_2d\":[";
  const size_t inl_step = std::max<size_t>(1, shown_match.inliers_2d.size() / 250);
  bool first = true;
  for (size_t i = 0; i < shown_match.inliers_2d.size(); i += inl_step) {
    if (!first) os << ",";
    first = false;
    os << "[" << shown_match.inliers_2d[i].x() << "," << shown_match.inliers_2d[i].y() << "]";
  }
  os << "],\"outliers_2d\":[";
  const size_t out_step = std::max<size_t>(1, shown_match.outliers_2d.size() / 250);
  first = true;
  for (size_t i = 0; i < shown_match.outliers_2d.size(); i += out_step) {
    if (!first) os << ",";
    first = false;
    os << "[" << shown_match.outliers_2d[i].x() << "," << shown_match.outliers_2d[i].y() << "]";
  }
  os << "]}}";

  std_msgs::msg::String m;
  m.data = os.str();
  status_pub_->publish(m);
}

}  // namespace pnav_localization

RCLCPP_COMPONENTS_REGISTER_NODE(pnav_localization::LocalizerNode)
