#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <localization_interfaces/msg/frontend_frame.hpp>
#include <localization_interfaces/msg/frontend_odometry.hpp>
#include <localization_interfaces/msg/frontend_session.hpp>
#include <localization_interfaces/msg/localization_health.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>
#include <vector>

#include "pnav_localization/localizer_node.hpp"
#include "pnav_localization/pcd_io.hpp"

namespace {

std::string writeTempNavConfig(const std::string& name, const std::string& yaml_body) {
  const auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream ofs(path);
  ofs << yaml_body;
  return path.string();
}

builtin_interfaces::msg::Time makeStamp(int32_t sec, uint32_t nsec) {
  builtin_interfaces::msg::Time t;
  t.sec = sec;
  t.nanosec = nsec;
  return t;
}

int64_t toNs(const builtin_interfaces::msg::Time& t) {
  return static_cast<int64_t>(t.sec) * 1000000000LL + static_cast<int64_t>(t.nanosec);
}

class RclcppGuard {
 public:
  RclcppGuard() {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  ~RclcppGuard() {
    if (rclcpp::ok()) rclcpp::shutdown();
  }
};

}  // namespace

TEST(LocalizerNodeTest, OldFrontendFrameNeverRewindsPublishedOdomOrTf) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_ts";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_ts.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [1.0, 2.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_ts_tester");

  std::vector<nav_msgs::msg::Odometry> odoms;
  std::vector<int64_t> tf_stamps;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 20, [&](const nav_msgs::msg::Odometry::SharedPtr m) { odoms.push_back(*m); });
  auto tf_sub = tester->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 20, [&](const tf2_msgs::msg::TFMessage::SharedPtr m) {
        for (const auto& tr : m->transforms) {
          if (tr.child_frame_id == "gimbal_nav") {
            tf_stamps.push_back(toNs(tr.header.stamp));
          }
        }
      });

  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 20);
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 20);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);

  auto pump = [&](int ms = 40) {
    const auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < t_end) {
      exec.spin_some();
    }
  };
  pump(50);

  auto makeOdomMsg = [&](int32_t sec, uint32_t nsec, double x) {
    localization_interfaces::msg::FrontendOdometry m;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(sec, nsec);
    m.odometry.pose.pose.position.x = x;
    m.odometry.pose.pose.orientation.w = 1.0;
    return m;
  };

  // 1. Publish 200Hz FrontendOdometry at t=2.400s and t=2.448s
  pred_pub->publish(makeOdomMsg(2, 400000000u, 0.10));
  pump(30);
  pred_pub->publish(makeOdomMsg(2, 448000000u, 0.25));
  pump(30);

  // 2. Publish older scan-end FrontendFrame at t=2.400s (position x=0.10): must NOT rewind TF or odom!
  localization_interfaces::msg::FrontendFrame frame_msg;
  frame_msg.epoch = 1;
  frame_msg.odometry = makeOdomMsg(2, 400000000u, 0.10).odometry;
  frame_pub->publish(frame_msg);
  pump(30);

  // 3. Publish newer FrontendOdometry at t=2.452s
  pred_pub->publish(makeOdomMsg(2, 452000000u, 0.26));
  pump(30);

  ASSERT_GE(odoms.size(), 3u);
  ASSERT_GE(tf_stamps.size(), 3u);
  for (size_t i = 1; i < odoms.size(); ++i) {
    EXPECT_GT(toNs(odoms[i].header.stamp), toNs(odoms[i - 1].header.stamp))
        << "Odometry timestamp regressed at index " << i;
    EXPECT_GE(odoms[i].pose.pose.position.x, odoms[i - 1].pose.pose.position.x - 1e-6)
        << "Odometry position snapped backward from stale FrontendFrame!";
  }
  for (size_t i = 1; i < tf_stamps.size(); ++i) {
    EXPECT_GT(tf_stamps[i], tf_stamps[i - 1]) << "TF timestamp regressed at index " << i;
  }

  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

TEST(LocalizerNodeTest, EpochChangeRejectsOldFrameWithoutConsumingReanchorAndRecoversOnClockReset) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_epoch_reset";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_epoch_reset.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [1.0, 2.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_epoch_reset_tester");

  std::vector<nav_msgs::msg::Odometry> odoms;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 30, [&](const nav_msgs::msg::Odometry::SharedPtr m) { odoms.push_back(*m); });
  auto sess_pub = tester->create_publisher<localization_interfaces::msg::FrontendSession>(
      "/frontend/session", rclcpp::QoS(5).reliable().transient_local());
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 30);
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 30);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);
  auto pump = [&](int ms = 35) {
    const auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < t_end) exec.spin_some();
  };
  pump(50);

  auto pubOdom = [&](uint64_t inst, uint64_t epoch, int32_t sec, uint32_t nsec, double odom_x) {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = inst;
    m.epoch = epoch;
    m.odometry.header.stamp = makeStamp(sec, nsec);
    m.odometry.pose.pose.position.x = odom_x;
    m.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(m);
    pump(25);
  };
  auto pubFrame = [&](uint64_t inst, uint64_t epoch, int32_t sec, uint32_t nsec, double odom_x) {
    localization_interfaces::msg::FrontendFrame m;
    m.instance_id = inst;
    m.epoch = epoch;
    m.odometry.header.stamp = makeStamp(sec, nsec);
    m.odometry.pose.pose.position.x = odom_x;
    m.odometry.pose.pose.orientation.w = 1.0;
    frame_pub->publish(m);
    pump(25);
  };

  // 1. Establish initial map pose at x = 1.0 + 0.50 = 1.50 at t=5.040s (epoch 1)
  pubOdom(7, 1, 5, 0u, 0.00);
  pubOdom(7, 1, 5, 40000000u, 0.50);
  ASSERT_EQ(odoms.size(), 2u);
  EXPECT_NEAR(odoms.back().pose.pose.position.x, 1.50, 1e-4);

  // 2. Epoch advances to 2 -> schedules seamless re-anchor at last valid map pose (x=1.50)
  localization_interfaces::msg::FrontendSession sess;
  sess.instance_id = 7;
  sess.epoch = 2;
  sess_pub->publish(sess);
  pump(25);

  // 3. Stale old-epoch AND out-of-order old-timestamp frames with bogus x=99.0:
  //    must be rejected BEFORE consuming pending_epoch_reanchor_ or corrupting state!
  pubFrame(7, 1, 5, 0u, 99.0);
  pubFrame(7, 2, 5, 10000000u, 99.0);
  EXPECT_EQ(odoms.size(), 2u) << "Stale frames after epoch change must not publish!";

  // 4. First valid new-epoch frame at t=5.100s with reset ZLIO odom_x=0.0 must preserve map x=1.50!
  pubFrame(7, 2, 5, 100000000u, 0.0);
  ASSERT_EQ(odoms.size(), 3u);
  EXPECT_EQ(toNs(odoms.back().header.stamp), 5100000000LL);
  EXPECT_NEAR(odoms.back().pose.pose.position.x, 1.50, 1e-4)
      << "Old-timestamp frame consumed pending_epoch_reanchor_ or corrupted T_map_odom_!";

  // 5. Bag/sim clock reset backward (t=5.100s -> t=0.100s, epoch=1): must reset stamp gate and never wedge!
  pubOdom(7, 1, 0, 100000000u, 0.00);
  pubOdom(7, 1, 0, 140000000u, 0.20);
  ASSERT_EQ(odoms.size(), 5u) << "Publications wedged after backward sim/bag clock reset!";
  EXPECT_EQ(toNs(odoms[3].header.stamp), 100000000LL);
  EXPECT_EQ(toNs(odoms[4].header.stamp), 140000000LL);
  EXPECT_NEAR(odoms[4].pose.pose.position.x, 1.70, 1e-4);

  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

TEST(LocalizerNodeTest, RmucSpawnInitializesMapZFromTerrainGroundPlusGimbalHeight) {
  const std::string rmuc_terrain = std::filesystem::absolute("maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin").string();
  if (!std::filesystem::exists(rmuc_terrain)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << rmuc_terrain;
  }

  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_rmuc_z";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_rmuc_z.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [4.44, 7.37, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "  terrain_file: " + rmuc_terrain + "\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_rmuc_z_tester");

  nav_msgs::msg::Odometry last_odom;
  bool got_odom = false;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 10, [&](const nav_msgs::msg::Odometry::SharedPtr m) {
        last_odom = *m;
        got_odom = true;
      });
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);

  localization_interfaces::msg::FrontendOdometry pred;
  pred.epoch = 1;
  pred.odometry.header.stamp = makeStamp(1, 0);
  pred.odometry.pose.pose.orientation.w = 1.0;
  pred_pub->publish(pred);

  const auto t_end = std::chrono::steady_clock::now() + std::chrono::milliseconds(200);
  while (std::chrono::steady_clock::now() < t_end && !got_odom) {
    exec.spin_some();
  }

  ASSERT_TRUE(got_odom);
  EXPECT_NEAR(last_odom.pose.pose.position.x, 4.44, 1e-3);
  EXPECT_NEAR(last_odom.pose.pose.position.y, 7.37, 1e-3);
  // RMUC spawn ground z (~0.30m) + gimbal_height_m (0.05m) => ~0.35m (must NOT be 0.05m!)
  EXPECT_NEAR(last_odom.pose.pose.position.z, 0.35, 0.04);

  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

TEST(LocalizerNodeTest, AutoMapSavePeriodIsLoadedFromYamlAndFlushesPeriodically) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_automap_period";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_automap_period.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [1.0, 2.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "matcher:\n"
      "  match_z_min_m: 0.08\n"
      "  match_z_max_m: 1.00\n"
      "  auto_map_save_period_s: 1.0\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_automap_period_tester");

  std::string last_status;
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/localization/status_json", 10, [&](const std_msgs::msg::String::SharedPtr m) { last_status = m->data; });
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);

  // Build a minimal PointCloud2 with two points inside [0.08, 1.00]m z-band.
  localization_interfaces::msg::FrontendFrame frame_msg;
  frame_msg.epoch = 1;
  frame_msg.odometry.header.stamp = makeStamp(1, 0);
  frame_msg.odometry.pose.pose.orientation.w = 1.0;
  frame_msg.cloud.height = 1;
  frame_msg.cloud.width = 2;
  frame_msg.cloud.point_step = 12;
  frame_msg.cloud.row_step = 24;
  frame_msg.cloud.is_dense = true;
  const char* names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<uint32_t>(i * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    frame_msg.cloud.fields.push_back(f);
  }
  const float pts[6] = {1.0f, 0.0f, 0.30f, 1.0f, 0.0f, 0.30f};
  frame_msg.cloud.data.resize(sizeof(pts));
  std::memcpy(frame_msg.cloud.data.data(), pts, sizeof(pts));

  frame_pub->publish(frame_msg);

  const auto expected_pcd = session_dir / "auto_map" / "prior_low.pcd";
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(2200);
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    if (std::filesystem::exists(expected_pcd) &&
        last_status.find("\"auto_map_save_period_s\":1.000") != std::string::npos &&
        last_status.find("\"auto_map_flushes\":1") != std::string::npos) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }

  EXPECT_NE(last_status.find("\"auto_map_save_period_s\":1.000"), std::string::npos) << last_status;
  EXPECT_TRUE(std::filesystem::exists(expected_pcd))
      << "AutoMapper did not flush within configured 1.0s period; status=" << last_status;
  EXPECT_TRUE(std::filesystem::exists(session_dir / "auto_map" / "map_full.pcd"))
      << "Full 3D room map_full.pcd was not flushed alongside prior_low.pcd!";

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

TEST(LocalizerNodeTest, PureMappingModeIgnoresOfficialTerrainElevationAndPriorRoi) {
  const std::string rmuc_dir = std::filesystem::absolute("maps/rmuc/RMUC2027_V1.0.0_terrain").string();
  const std::string rmuc_terrain = rmuc_dir + "/terrain.bin";
  if (!std::filesystem::exists(rmuc_terrain)) {
    GTEST_SKIP() << "RMUC terrain.bin not present at " << rmuc_terrain;
  }

  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_pure_unfamiliar";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_pure_unfamiliar.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [4.44, 7.37, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "  prior_map_dir: " + rmuc_dir + "\n"
      "  terrain_file: " + rmuc_terrain + "\n"
      "matcher:\n"
      "  match_z_min_m: 0.08\n"
      "  match_z_max_m: 0.80\n"
      "  auto_map_save_period_s: 1.0\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_pure_unfamiliar_tester");

  nav_msgs::msg::Odometry last_odom;
  bool got_odom = false;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 10, [&](const nav_msgs::msg::Odometry::SharedPtr m) {
        last_odom = *m;
        got_odom = true;
      });
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 10);
  auto cmd_pub = tester->create_publisher<std_msgs::msg::String>("/localization/command_json", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);

  // Publish a frame far outside RMUC [0..28, 0..15] ROI (-10, -10) with both a floor point (z=0.0) and a wall point (z=0.30).
  localization_interfaces::msg::FrontendFrame frame_msg;
  frame_msg.epoch = 1;
  frame_msg.odometry.header.stamp = makeStamp(1, 0);
  frame_msg.odometry.pose.pose.position.x = -14.44;
  frame_msg.odometry.pose.pose.position.y = -17.37;
  frame_msg.odometry.pose.pose.orientation.w = 1.0;
  frame_msg.cloud.height = 1;
  frame_msg.cloud.width = 4;
  frame_msg.cloud.point_step = 12;
  frame_msg.cloud.row_step = 48;
  frame_msg.cloud.is_dense = true;
  const char* names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<uint32_t>(i * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    frame_msg.cloud.fields.push_back(f);
  }
  // Sensor is at map z=0.05 -> p.z=-0.05 lands at map z=0.0 (floor), p.z=+0.25 lands at map z=0.30 (wall).
  const float pts[12] = {
      1.0f, 0.0f, -0.05f,
      1.0f, 0.0f, -0.05f,
      1.2f, 0.0f,  0.25f,
      1.2f, 0.0f,  0.25f,
  };
  frame_msg.cloud.data.resize(sizeof(pts));
  std::memcpy(frame_msg.cloud.data.data(), pts, sizeof(pts));

  frame_pub->publish(frame_msg);
  for (int i = 0; i < 20; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_TRUE(got_odom);
  // Pure mapping mode must anchor to flat ground (0.05m), NOT RMUC elevated deck (0.35m)!
  EXPECT_NEAR(last_odom.pose.pose.position.z, 0.05, 1e-3);

  std_msgs::msg::String flush_cmd;
  flush_cmd.data = "{\"action\":\"flush_auto_map\"}";
  cmd_pub->publish(flush_cmd);
  for (int i = 0; i < 20; ++i) {
    exec.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  pnav_localization::PointList low_pts, full_pts;
  ASSERT_TRUE(pnav_localization::readPcdFile((session_dir / "auto_map" / "prior_low.pcd").string(), low_pts));
  ASSERT_TRUE(pnav_localization::readPcdFile((session_dir / "auto_map" / "map_full.pcd").string(), full_pts));
  // Points at map (-8.8, -10.0) are well outside RMUC ROI and must NOT be clipped!
  EXPECT_GE(low_pts.size(), 1u);
  EXPECT_GE(full_pts.size(), 2u);
  bool saw_floor = false;
  for (const auto& p : full_pts) {
    if (std::abs(p.z()) < 0.04f) saw_floor = true;
  }
  EXPECT_TRUE(saw_floor) << "map_full.pcd must preserve floor points for custom-room terrain generation!";

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

TEST(LocalizerNodeTest, HotReloadMapAndSwitchToNoPriorResetsDeckElevationAndAutoMap) {
  const std::string rmuc_dir = std::filesystem::absolute("maps/rmuc/RMUC2027_V1.0.0_terrain").string();
  const std::string rmul_dir = std::filesystem::absolute("maps/rmul/RMUL2027_3V3_V1.0.0_terrain").string();
  if (!std::filesystem::exists(rmuc_dir + "/terrain.bin") ||
      !std::filesystem::exists(rmul_dir + "/terrain.bin")) {
    GTEST_SKIP() << "RMUC/RMUL official maps not present";
  }

  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_hot_reload";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_hot_reload.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [4.44, 7.37, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "  prior_map_dir: " + rmuc_dir + "\n"
      "  terrain_file: " + rmuc_dir + "/terrain.bin\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_hot_reload_tester");

  nav_msgs::msg::Odometry last_odom;
  bool got_odom = false;
  std::string last_status;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 10, [&](const nav_msgs::msg::Odometry::SharedPtr m) {
        last_odom = *m;
        got_odom = true;
      });
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/localization/status_json", 10, [&](const std_msgs::msg::String::SharedPtr m) { last_status = m->data; });
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 10);
  auto cmd_pub = tester->create_publisher<std_msgs::msg::String>("/localization/command_json", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);

  auto pump = [&](int ms) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };
  pump(100);

  // 1. Initial RMUC pose sits on ~0.30m deck (+ 0.05m gimbal => ~0.35m)
  localization_interfaces::msg::FrontendOdometry pred;
  pred.epoch = 1;
  pred.odometry.header.stamp = makeStamp(1, 0);
  pred.odometry.pose.pose.orientation.w = 1.0;
  pred_pub->publish(pred);
  pump(250);
  ASSERT_TRUE(got_odom);
  EXPECT_NEAR(last_odom.pose.pose.position.z, 0.35, 0.04);
  EXPECT_NE(last_status.find("RMUC2027_V1.0.0_terrain"), std::string::npos) << last_status;

  // 2. Dynamic switch to no-prior mode must re-anchor cleanly to (0, 0, z=0.05) instead of inheriting RMUC deck Z!
  std_msgs::msg::String sw_cmd;
  sw_cmd.data = "{\"action\":\"set_switches\",\"use_prior_terrain_map\":false,\"reset_origin\":true}";
  cmd_pub->publish(sw_cmd);
  pump(120);
  pred.odometry.header.stamp = makeStamp(1, 200000000u);
  pred_pub->publish(pred);
  pump(150);
  EXPECT_NEAR(last_odom.pose.pose.position.x, 0.0, 1e-3);
  EXPECT_NEAR(last_odom.pose.pose.position.y, 0.0, 1e-3);
  EXPECT_NEAR(last_odom.pose.pose.position.z, 0.05, 1e-3);

  // 3. Rewrite navigation_config to RMUL and hot-reload -> loaded_prior_path & spawn pose update live!
  writeTempNavConfig(
      "pnav_test_loc_hot_reload.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [1.25, 1.25, 1.5708]\n"
      "  gimbal_height_m: 0.05\n"
      "  prior_map_dir: " + rmul_dir + "\n"
      "  terrain_file: " + rmul_dir + "/terrain.bin\n");
  last_status.clear();
  std_msgs::msg::String rel_cmd;
  rel_cmd.data = "{\"action\":\"reload_map\"}";
  cmd_pub->publish(rel_cmd);
  pump(250);
  pred.odometry.header.stamp = makeStamp(1, 400000000u);
  pred_pub->publish(pred);
  pump(250);
  EXPECT_NE(last_status.find("RMUL2027_3V3_V1.0.0_terrain"), std::string::npos) << last_status;
  EXPECT_NEAR(last_odom.pose.pose.position.x, 1.25, 1e-3);
  EXPECT_NEAR(last_odom.pose.pose.position.y, 1.25, 1e-3);
  EXPECT_NEAR(last_odom.pose.pose.position.z, 0.05, 0.03);

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

// Regression L-02, L-07 & L-08:
// 1) Late /tf_static arrival re-anchors cleanly without 180-deg yaw flip.
// 2) Twist transform includes rigid-body lever-arm term (w x r_sensor_to_body).
// 3) Epoch re-anchor is strictly 4-DOF (yaw + translation), never baking roll/pitch tilt into map -> lio_odom.
TEST(LocalizerNodeTest, LateTfReanchorLeverArmTwistAndFourDofEpochReanchor) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_lever_4dof";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_lever_4dof.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [2.0, 3.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_lever_4dof_tester");

  std::vector<nav_msgs::msg::Odometry> odoms;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 20, [&](const nav_msgs::msg::Odometry::SharedPtr m) { odoms.push_back(*m); });
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 20);
  auto sess_pub = tester->create_publisher<localization_interfaces::msg::FrontendSession>(
      "/frontend/session", rclcpp::QoS(5).reliable().transient_local());
  auto tf_static_pub = tester->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(10).reliable().transient_local());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);
  auto pump = [&](int ms = 35) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) exec.spin_some();
  };
  pump(40);

  // 1. First odom arrives BEFORE /tf_static (sensor at origin, identity pose)
  {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 0);
    m.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(m);
    pump(35);
  }
  ASSERT_EQ(odoms.size(), 1u);
  EXPECT_NEAR(odoms.back().pose.pose.position.x, 2.0, 1e-4);
  EXPECT_NEAR(odoms.back().pose.pose.position.y, 3.0, 1e-4);

  // 2. Late /tf_static arrives: mid360_imu_link -> gimbal_nav has t=(0.20, 0, 0) and 180-deg yaw!
  {
    tf2_msgs::msg::TFMessage tfm;
    geometry_msgs::msg::TransformStamped ts;
    ts.header.stamp = makeStamp(1, 10000000u);
    ts.header.frame_id = "mid360_imu_link";
    ts.child_frame_id = "gimbal_nav";
    ts.transform.translation.x = 0.20;
    ts.transform.rotation.z = 1.0;  // 180 deg yaw
    ts.transform.rotation.w = 0.0;
    tfm.transforms.push_back(ts);
    tf_static_pub->publish(tfm);
    pump(50);
  }

  // 3. Next odom with pure yaw spin w_z = +2.0 rad/s, v_sensor = 0:
  //    - Pose must remain cleanly anchored at spawn (2.0, 3.0, yaw=0.0) without 180-deg flip!
  //    - Lever-arm velocity: v_sensor + w x r = (0,0,0) + (0,0,2) x (0.20,0,0) = (0, +0.40, 0) in sensor;
  //      rotated by R_body_sensor = Rz(-pi) -> (0, -0.40, 0) in body!
  {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 50000000u);
    m.odometry.pose.pose.orientation.w = 1.0;
    m.odometry.twist.twist.angular.z = 2.0;
    pred_pub->publish(m);
    pump(35);
  }
  ASSERT_EQ(odoms.size(), 2u);
  EXPECT_NEAR(odoms.back().pose.pose.position.x, 2.0, 1e-3);
  EXPECT_NEAR(odoms.back().pose.pose.position.y, 3.0, 1e-3);
  const auto& q_late = odoms.back().pose.pose.orientation;
  const double yaw_late = std::atan2(2.0 * (q_late.w * q_late.z + q_late.x * q_late.y),
                                     1.0 - 2.0 * (q_late.y * q_late.y + q_late.z * q_late.z));
  EXPECT_NEAR(yaw_late, 0.0, 1e-3) << "Late /tf_static must re-anchor cleanly without 180-deg flip!";
  EXPECT_NEAR(odoms.back().twist.twist.linear.y, -0.40, 1e-3)
      << "Lever-arm twist transform missing w x r_sensor_to_body!";

  // 4. Tilt the robot momentarily (20 deg pitch) then advance epoch -> 4-DOF re-anchor must NOT bake tilt
  //    into T_map_odom_ when the new epoch resumes level!
  {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 100000000u);
    const Eigen::Quaterniond q_tilt(Eigen::AngleAxisd(0.35, Eigen::Vector3d::UnitY()));
    m.odometry.pose.pose.orientation.w = q_tilt.w();
    m.odometry.pose.pose.orientation.x = q_tilt.x();
    m.odometry.pose.pose.orientation.y = q_tilt.y();
    m.odometry.pose.pose.orientation.z = q_tilt.z();
    pred_pub->publish(m);
    pump(35);
  }
  {
    localization_interfaces::msg::FrontendSession sess;
    sess.instance_id = 1;
    sess.epoch = 2;
    sess_pub->publish(sess);
    pump(30);

    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 2;
    m.odometry.header.stamp = makeStamp(1, 200000000u);
    m.odometry.pose.pose.orientation.w = 1.0;  // Level in new epoch
    pred_pub->publish(m);
    pump(35);
  }
  ASSERT_GE(odoms.size(), 4u);
  const auto& q_after = odoms.back().pose.pose.orientation;
  const Eigen::Matrix3d R_after = Eigen::Quaterniond(q_after.w, q_after.x, q_after.y, q_after.z).toRotationMatrix();
  // Z-axis of body must remain upright (R(2,2) ≈ 1.0), proving tilt was NOT baked into T_map_odom_!
  EXPECT_NEAR(R_after(2, 2), 1.0, 1e-3) << "4-DOF epoch re-anchor baked transient pitch tilt into T_map_odom_!";

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

namespace {

sensor_msgs::msg::PointCloud2 encodeCloudXYZ(const pnav_localization::PointList& pts) {
  sensor_msgs::msg::PointCloud2 msg;
  msg.height = 1;
  msg.width = static_cast<uint32_t>(pts.size());
  msg.point_step = 12;
  msg.row_step = msg.width * 12;
  msg.is_dense = true;
  const char* names[3] = {"x", "y", "z"};
  for (int i = 0; i < 3; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<uint32_t>(i * 4);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    msg.fields.push_back(f);
  }
  msg.data.resize(pts.size() * 12);
  for (size_t i = 0; i < pts.size(); ++i) {
    const float xyz[3] = {pts[i].x(), pts[i].y(), pts[i].z()};
    std::memcpy(msg.data.data() + i * 12, xyz, 12);
  }
  return msg;
}

void writeFlatOrSlopedTerrainBin(const std::filesystem::path& path,
                                 uint32_t w, uint32_t h, float res_m,
                                 const std::function<float(uint32_t, uint32_t)>& z_fn) {
  std::vector<uint8_t> labels(static_cast<size_t>(w) * h, 0);
  std::vector<uint8_t> triggers(static_cast<size_t>(w) * h, 0);
  std::vector<float> z_ground(static_cast<size_t>(w) * h, 0.0f);
  for (uint32_t r = 0; r < h; ++r) {
    for (uint32_t c = 0; c < w; ++c) {
      z_ground[static_cast<size_t>(r) * w + c] = z_fn(r, c);
    }
  }
  std::ofstream ofs(path, std::ios::binary);
  ofs.write("PNAVTRN2", 8);
  const uint32_t ver = 2;
  ofs.write(reinterpret_cast<const char*>(&ver), 4);
  ofs.write(reinterpret_cast<const char*>(&w), 4);
  ofs.write(reinterpret_cast<const char*>(&h), 4);
  ofs.write(reinterpret_cast<const char*>(&res_m), 4);
  const float ox = 0.0f, oy = 0.0f, tm = 1.0f;
  ofs.write(reinterpret_cast<const char*>(&ox), 4);
  ofs.write(reinterpret_cast<const char*>(&oy), 4);
  ofs.write(reinterpret_cast<const char*>(&tm), 4);
  ofs.write(reinterpret_cast<const char*>(labels.data()), static_cast<std::streamsize>(labels.size()));
  ofs.write(reinterpret_cast<const char*>(triggers.data()), static_cast<std::streamsize>(triggers.size()));
  ofs.write(reinterpret_cast<const char*>(z_ground.data()),
            static_cast<std::streamsize>(z_ground.size() * sizeof(float)));
}

pnav_localization::PointList makeBoxArenaPrior(float z_base = 0.0f) {
  pnav_localization::PointList pts;
  auto addWall = [&](float x0, float y0, float x1, float y1) {
    const float len = std::hypot(x1 - x0, y1 - y0);
    const int steps = std::max(2, static_cast<int>(len / 0.08f));
    for (int i = 0; i <= steps; ++i) {
      const float t = static_cast<float>(i) / steps;
      const float x = x0 + t * (x1 - x0);
      const float y = y0 + t * (y1 - y0);
      for (float z = z_base + 0.12f; z <= z_base + 0.85f; z += 0.08f) {
        pts.emplace_back(x, y, z);
      }
    }
  };
  addWall(0.5f, 0.5f, 11.5f, 0.5f);
  addWall(11.5f, 0.5f, 11.5f, 7.5f);
  addWall(11.5f, 7.5f, 0.5f, 7.5f);
  addWall(0.5f, 7.5f, 0.5f, 0.5f);
  addWall(3.5f, 2.0f, 5.5f, 2.0f);
  addWall(5.5f, 2.0f, 5.5f, 5.0f);
  addWall(7.5f, 3.0f, 9.0f, 3.0f);
  return pts;
}

}  // namespace

TEST(LocalizerNodeTest, EpochResetClampsBlownUpZAndSoftMatchGentlyCorrectsDriftedZ) {
  RclcppGuard guard;
  const auto work_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_z_fix";
  std::filesystem::remove_all(work_dir);
  std::filesystem::create_directories(work_dir / "map");
  const auto session_dir = work_dir / "session";

  // Terrain: flat z=0.30m for x < 6.0, smooth 10% ramp rising from 0.30m at x=6.0 to 0.60m at x=9.0
  const auto terr_bin = work_dir / "map" / "terrain.bin";
  writeFlatOrSlopedTerrainBin(terr_bin, 120, 80, 0.10f, [](uint32_t, uint32_t c) {
    const float x = (c + 0.5f) * 0.10f;
    if (x < 6.0f) return 0.30f;
    if (x > 9.0f) return 0.60f;
    return 0.30f + 0.10f * (x - 6.0f);
  });

  // Prior walls sitting on terrain z_ground(x)
  pnav_localization::PointList prior;
  for (const auto& p : makeBoxArenaPrior(0.0f)) {
    const float gz = (p.x() < 6.0f) ? 0.30f : ((p.x() > 9.0f) ? 0.60f : (0.30f + 0.10f * (p.x() - 6.0f)));
    prior.emplace_back(p.x(), p.y(), p.z() + gz);
  }
  ASSERT_TRUE(pnav_localization::writePcdAtomic((work_dir / "map" / "prior_low.pcd").string(), prior));

  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_z_fix.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: true\n"
      "  mid_match_relocalization: false\n"
      "arena:\n"
      "  spawn_pose_self: [2.5, 4.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "  prior_map_dir: " + (work_dir / "map").string() + "\n"
      "  terrain_file: " + terr_bin.string() + "\n"
      "matcher:\n"
      "  match_z_min_m: 0.08\n"
      "  match_z_max_m: 1.00\n"
      "  continuous_period_s: 0.1\n"
      "  soft_max_z_step_m: 0.02\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_z_fix_tester");

  nav_msgs::msg::Odometry last_odom;
  bool got_odom = false;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 30, [&](const nav_msgs::msg::Odometry::SharedPtr m) {
        last_odom = *m;
        got_odom = true;
      });
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 30);
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 30);
  auto sess_pub = tester->create_publisher<localization_interfaces::msg::FrontendSession>(
      "/frontend/session", rclcpp::QoS(5).reliable().transient_local());

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);
  auto pump = [&](int ms = 40) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };
  pump(50);

  // 1. Simulate ZLIO vertical blow-up before epoch reset (odom z jumps to +1.04m -> map z=1.39m!)
  {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 0);
    m.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(m);
    pump(35);
    ASSERT_TRUE(got_odom);
    EXPECT_NEAR(last_odom.pose.pose.position.z, 0.35, 0.02);

    m.odometry.header.stamp = makeStamp(1, 200000000u);
    m.odometry.pose.pose.position.z = 1.04;  // blown up to map z=1.39m!
    pred_pub->publish(m);
    pump(35);
    EXPECT_NEAR(last_odom.pose.pose.position.z, 1.39, 0.02);
  }

  // 2. ZLIO autonomous reset (epoch 1 -> 2): new-epoch odom starts at z=0.0; map Z MUST clamp back to ~0.35m!
  {
    localization_interfaces::msg::FrontendSession sess;
    sess.instance_id = 1;
    sess.epoch = 2;
    sess_pub->publish(sess);
    pump(30);

    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 2;
    m.odometry.header.stamp = makeStamp(1, 500000000u);
    m.odometry.pose.pose.position.z = 0.0;
    m.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(m);
    pump(40);
    EXPECT_NEAR(last_odom.pose.pose.position.z, 0.35, 0.02)
        << "Epoch reset froze pre-reset blown-up Z instead of clamping to terrain ground + body_height!";
  }

  // 3. Drive onto slope at x=7.5 (dx=+5.0, terrain z_ground=0.45m, true z=0.50m) with +0.08m vertical drift (z=0.58m),
  //    then feed clean scans: soft match must gently pull Z back toward 0.50m in <=0.02m steps!
  Eigen::Isometry3d T_slope_true = Eigen::Isometry3d::Identity();
  T_slope_true.translation() = Eigen::Vector3d(7.5, 4.0, 0.50);
  const Eigen::Isometry3d T_slope_inv = T_slope_true.inverse();
  pnav_localization::PointList slope_scan;
  for (const auto& pw : prior) {
    if ((pw.head<2>() - Eigen::Vector2f(7.5f, 4.0f)).norm() < 6.0f) {
      slope_scan.push_back((T_slope_inv * pw.cast<double>()).cast<float>());
    }
  }
  const auto cloud_msg = encodeCloudXYZ(slope_scan);

  double prev_z = 0.58;
  for (int step = 0; step < 6; ++step) {
    localization_interfaces::msg::FrontendFrame fm;
    fm.instance_id = 1;
    fm.epoch = 2;
    fm.odometry.header.stamp = makeStamp(2 + step, 0);
    fm.odometry.pose.pose.position.x = 5.0;   // map x = 2.5 + 5.0 = 7.5
    fm.odometry.pose.pose.position.y = 0.0;
    fm.odometry.pose.pose.position.z = 0.23;  // 0.35 + 0.23 = 0.58 (+0.08m drifted above slope 0.50m)
    fm.odometry.pose.pose.orientation.w = 1.0;
    fm.cloud = cloud_msg;
    frame_pub->publish(fm);
    pump(45);
    const double cur_z = last_odom.pose.pose.position.z;
    EXPECT_LE(prev_z - cur_z, 0.021 + 1e-4) << "Soft Z pull exceeded soft_max_z_step_m=0.02m!";
    prev_z = cur_z;
  }
  // After 5+ soft-match steps, Z must converge tightly to slope target 0.50m (0.45m slope + 0.05m body_h)
  EXPECT_NEAR(last_odom.pose.pose.position.z, 0.50, 0.025);

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(work_dir);
}

TEST(LocalizerNodeTest, DecoupledMidMatchRelocalizerSwitchOffVsOnAndPauseGate) {
  RclcppGuard guard;
  const auto work_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_mid_reloc";
  std::filesystem::remove_all(work_dir);
  std::filesystem::create_directories(work_dir / "map");
  const auto session_dir = work_dir / "session";

  const auto terr_bin = work_dir / "map" / "terrain.bin";
  writeFlatOrSlopedTerrainBin(terr_bin, 120, 80, 0.10f, [](uint32_t, uint32_t) { return 0.0f; });
  const auto prior = makeBoxArenaPrior(0.0f);
  ASSERT_TRUE(pnav_localization::writePcdAtomic((work_dir / "map" / "prior_low.pcd").string(), prior));

  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_mid_reloc.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "  mid_match_relocalization: false\n"
      "arena:\n"
      "  spawn_pose_self: [2.5, 4.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "  prior_map_dir: " + (work_dir / "map").string() + "\n"
      "  terrain_file: " + terr_bin.string() + "\n"
      "matcher:\n"
      "  match_z_min_m: 0.08\n"
      "  match_z_max_m: 1.00\n"
      "  continuous_period_s: 0.2\n"
      "  mid_match_cooldown_s: 1.0\n"
      "  mid_match_search_radius_m: 3.5\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_mid_reloc_tester");

  nav_msgs::msg::Odometry last_odom;
  std::string last_status;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 30, [&](const nav_msgs::msg::Odometry::SharedPtr m) { last_odom = *m; });
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/localization/status_json", 20, [&](const std_msgs::msg::String::SharedPtr m) { last_status = m->data; });
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 30);
  auto sess_pub = tester->create_publisher<localization_interfaces::msg::FrontendSession>(
      "/frontend/session", rclcpp::QoS(5).reliable().transient_local());
  auto cmd_pub = tester->create_publisher<std_msgs::msg::String>("/localization/command_json", 10);
  auto pause_pub = tester->create_publisher<std_msgs::msg::Bool>("/nav/pause_match_update", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);
  auto pump = [&](int ms = 50) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };
  pump(80);

  // Build scan from true kidnapped robot pose (4.0, 5.2, yaw=70 deg) while map believes it is at (2.5, 4.0, yaw=0)
  const double true_x = 4.0, true_y = 5.2, true_yaw = 70.0 * M_PI / 180.0;
  Eigen::Isometry3d T_true = Eigen::Isometry3d::Identity();
  T_true.linear() = Eigen::AngleAxisd(true_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  T_true.translation() = Eigen::Vector3d(true_x, true_y, 0.05);
  const Eigen::Isometry3d T_inv = T_true.inverse();
  pnav_localization::PointList kidnapped_scan;
  for (const auto& pw : prior) {
    if ((pw.head<2>() - Eigen::Vector2f(true_x, true_y)).norm() < 7.5f) {
      kidnapped_scan.push_back((T_inv * pw.cast<double>()).cast<float>());
    }
  }
  const auto cloud_msg = encodeCloudXYZ(kidnapped_scan);

  auto publishFrame = [&](uint64_t epoch, int32_t sec, uint32_t nsec) {
    localization_interfaces::msg::FrontendFrame fm;
    fm.instance_id = 1;
    fm.epoch = epoch;
    fm.odometry.header.stamp = makeStamp(sec, nsec);
    fm.odometry.pose.pose.orientation.w = 1.0;
    fm.cloud = cloud_msg;
    frame_pub->publish(fm);
    pump(40);
  };

  // 1. Switch OFF (default): epoch reset + post-reset frames MUST NOT trigger mid-match relocalization!
  publishFrame(1, 1, 0);
  publishFrame(1, 1, 100000000u);
  {
    localization_interfaces::msg::FrontendSession sess;
    sess.instance_id = 1;
    sess.epoch = 2;
    sess_pub->publish(sess);
    pump(30);
  }
  publishFrame(2, 2, 0);
  publishFrame(2, 2, 100000000u);
  pump(250);
  EXPECT_NE(last_status.find("\"mid_match_relocalization\":false"), std::string::npos) << last_status;
  EXPECT_NE(last_status.find("\"mid_match_reloc_triggers\":0"), std::string::npos) << last_status;
  EXPECT_NEAR(last_odom.pose.pose.position.x, 2.5, 0.05);

  // 2. Enable switch live, BUT set pause_match_update=true (TUNNEL_DUCK): epoch reset must NOT trigger!
  {
    std_msgs::msg::String cmd;
    cmd.data = "{\"action\":\"set_switches\",\"mid_match_relocalization\":true}";
    cmd_pub->publish(cmd);
    std_msgs::msg::Bool pb;
    pb.data = true;
    pause_pub->publish(pb);
    pump(50);

    localization_interfaces::msg::FrontendSession sess;
    sess.instance_id = 1;
    sess.epoch = 3;
    sess_pub->publish(sess);
    pump(30);
  }
  publishFrame(3, 3, 0);
  publishFrame(3, 3, 100000000u);
  pump(250);
  EXPECT_NE(last_status.find("\"mid_match_reloc_triggers\":0"), std::string::npos) << last_status;

  // 3. Unpause & trigger epoch reset (epoch 3 -> 4) with continuous_match_correction STILL FALSE (decoupled!):
  //    Must trigger async global relocalization and recover true pose (4.0, 5.2, yaw=70 deg)!
  {
    std_msgs::msg::Bool pb;
    pb.data = false;
    pause_pub->publish(pb);
    pump(40);

    localization_interfaces::msg::FrontendSession sess;
    sess.instance_id = 1;
    sess.epoch = 4;
    sess_pub->publish(sess);
    pump(30);
  }
  publishFrame(4, 5, 0);
  publishFrame(4, 5, 100000000u);

  const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(4000);
  while (std::chrono::steady_clock::now() < deadline) {
    exec.spin_some();
    if (last_status.find("\"mid_match_reloc_applied\":1") != std::string::npos) break;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  publishFrame(4, 6, 0);
  pump(120);

  EXPECT_NE(last_status.find("\"mid_match_relocalization\":true"), std::string::npos) << last_status;
  EXPECT_NE(last_status.find("\"mid_match_reloc_triggers\":1"), std::string::npos) << last_status;
  EXPECT_NE(last_status.find("\"mid_match_reloc_applied\":1"), std::string::npos) << last_status;
  EXPECT_NEAR(last_odom.pose.pose.position.x, true_x, 0.12);
  EXPECT_NEAR(last_odom.pose.pose.position.y, true_y, 0.12);

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(work_dir);
}

TEST(LocalizerNodeTest, ApplyPoseWithoutYawPreservesSpinningYawAndIncrementsMapEpoch) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_spin_apply";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_spin_apply.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "  match_on_startup: false\n"
      "  continuous_match_correction: false\n"
      "arena:\n"
      "  spawn_pose_self: [1.0, 1.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_spin_apply_tester");

  nav_msgs::msg::Odometry last_odom;
  localization_interfaces::msg::LocalizationHealth last_health;
  bool got_health = false;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 20, [&](const nav_msgs::msg::Odometry::SharedPtr m) { last_odom = *m; });
  auto health_sub = tester->create_subscription<localization_interfaces::msg::LocalizationHealth>(
      "/localization/health", 20, [&](const localization_interfaces::msg::LocalizationHealth::SharedPtr m) {
        last_health = *m;
        got_health = true;
      });
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 20);
  auto cmd_pub = tester->create_publisher<std_msgs::msg::String>("/localization/command_json", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);
  auto pump = [&](int ms = 50) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };
  pump(60);

  // 1. Establish initial odom at yaw=0, then spin to yaw=1.85 rad!
  const double spun_yaw = 1.85;
  {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 0);
    m.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(m);
    pump(40);

    m.odometry.header.stamp = makeStamp(1, 100000000u);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(spun_yaw, Eigen::Vector3d::UnitZ()));
    m.odometry.pose.pose.orientation.x = q.x();
    m.odometry.pose.pose.orientation.y = q.y();
    m.odometry.pose.pose.orientation.z = q.z();
    m.odometry.pose.pose.orientation.w = q.w();
    pred_pub->publish(m);
    pump(60);
  }
  ASSERT_TRUE(got_health);
  const uint64_t epoch_before = last_health.map_epoch;

  // 2. Send apply_pose with x, y ONLY (omitting "yaw"): must preserve spun_yaw (1.85), NEVER spawn_yaw (0.0)!
  {
    std_msgs::msg::String cmd;
    cmd.data = "{\"action\":\"apply_pose\",\"x\":3.5,\"y\":4.2}";
    cmd_pub->publish(cmd);
    pump(60);

    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 200000000u);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(spun_yaw, Eigen::Vector3d::UnitZ()));
    m.odometry.pose.pose.orientation.x = q.x();
    m.odometry.pose.pose.orientation.y = q.y();
    m.odometry.pose.pose.orientation.z = q.z();
    m.odometry.pose.pose.orientation.w = q.w();
    pred_pub->publish(m);
    pump(60);
  }

  EXPECT_NEAR(last_odom.pose.pose.position.x, 3.5, 1e-3);
  EXPECT_NEAR(last_odom.pose.pose.position.y, 4.2, 1e-3);
  const auto& qo = last_odom.pose.pose.orientation;
  const double out_yaw = std::atan2(2.0 * (qo.w * qo.z + qo.x * qo.y),
                                    1.0 - 2.0 * (qo.y * qo.y + qo.z * qo.z));
  EXPECT_NEAR(out_yaw, spun_yaw, 1e-3)
      << "apply_pose omitting 'yaw' overwrote spinning robot yaw with spawn_yaw_!";
  EXPECT_GT(last_health.map_epoch, epoch_before)
      << "Discrete apply_pose snap must increment map_epoch!";

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}

TEST(LocalizerNodeTest, ApplyCandidateIsolatedFromContinuousSoftMatchAndHealthBlackoutTransitions) {
  RclcppGuard guard;
  const auto work_dir = std::filesystem::temp_directory_path() / "pnav_test_loc_cand_health";
  std::filesystem::remove_all(work_dir);
  std::filesystem::create_directories(work_dir / "map");
  const auto session_dir = work_dir / "session";

  const auto terr_bin = work_dir / "map" / "terrain.bin";
  writeFlatOrSlopedTerrainBin(terr_bin, 120, 80, 0.10f, [](uint32_t, uint32_t) { return 0.0f; });
  const auto prior = makeBoxArenaPrior(0.0f);
  ASSERT_TRUE(pnav_localization::writePcdAtomic((work_dir / "map" / "prior_low.pcd").string(), prior));

  const std::string cfg_path = writeTempNavConfig(
      "pnav_test_loc_cand_health.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "  match_on_startup: true\n"
      "  continuous_match_correction: true\n"
      "  mid_match_relocalization: true\n"
      "arena:\n"
      "  spawn_pose_self: [2.5, 4.0, 0.0]\n"
      "  gimbal_height_m: 0.05\n"
      "  prior_map_dir: " + (work_dir / "map").string() + "\n"
      "  terrain_file: " + terr_bin.string() + "\n"
      "matcher:\n"
      "  match_z_min_m: 0.08\n"
      "  match_z_max_m: 1.00\n"
      "  continuous_period_s: 0.1\n"
      "  mid_match_cooldown_s: 1.0\n");

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto loc_node = std::make_shared<pnav_localization::LocalizerNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("localizer_cand_health_tester");

  using Health = localization_interfaces::msg::LocalizationHealth;
  nav_msgs::msg::Odometry last_odom;
  Health last_health;
  bool got_health = false;
  std::string last_status;
  auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 30, [&](const nav_msgs::msg::Odometry::SharedPtr m) { last_odom = *m; });
  auto health_sub = tester->create_subscription<Health>(
      "/localization/health", 30, [&](const Health::SharedPtr m) {
        last_health = *m;
        got_health = true;
      });
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/localization/status_json", 20, [&](const std_msgs::msg::String::SharedPtr m) { last_status = m->data; });
  auto pred_pub = tester->create_publisher<localization_interfaces::msg::FrontendOdometry>("/frontend/odometry", 30);
  auto frame_pub = tester->create_publisher<localization_interfaces::msg::FrontendFrame>("/frontend/frame", 30);
  auto cmd_pub = tester->create_publisher<std_msgs::msg::String>("/localization/command_json", 10);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(loc_node);
  exec.add_node(tester);
  auto pump = [&](int ms = 50) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };
  pump(80);

  auto makeScanAt = [&](double x, double y, double yaw) {
    Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    T.translation() = Eigen::Vector3d(x, y, 0.05);
    const Eigen::Isometry3d T_inv = T.inverse();
    pnav_localization::PointList pts;
    for (const auto& pw : prior) {
      if ((pw.head<2>() - Eigen::Vector2f(static_cast<float>(x), static_cast<float>(y))).norm() < 7.5f) {
        pts.push_back((T_inv * pw.cast<double>()).cast<float>());
      }
    }
    return encodeCloudXYZ(pts);
  };

  // 1. Before startup match locks, Decision A2 must emit MODE_STARTUP_UNLOC with recommended_max_vel_mps=1.4!
  {
    localization_interfaces::msg::FrontendOdometry m;
    m.instance_id = 1;
    m.epoch = 1;
    m.odometry.header.stamp = makeStamp(1, 0);
    m.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(m);
    pump(80);
  }
  ASSERT_TRUE(got_health);
  EXPECT_EQ(last_health.health_mode, Health::MODE_STARTUP_UNLOC);
  EXPECT_FALSE(last_health.locked);
  EXPECT_NEAR(last_health.recommended_max_vel_mps, 1.4f, 0.05f);

  // 2. Startup auto-lock via clean live frames at true pose (2.6, 4.1) -> MODE_LOCKED, map_epoch increments!
  const auto scan_start = makeScanAt(2.6, 4.1, 0.0);
  int64_t t_ms = 1200;
  auto pubKeepaliveFrame = [&](const sensor_msgs::msg::PointCloud2& cloud, double ox = 0.0) {
    localization_interfaces::msg::FrontendFrame fm;
    fm.instance_id = 1;
    fm.epoch = 1;
    fm.odometry.header.stamp =
        makeStamp(static_cast<int32_t>(t_ms / 1000), static_cast<uint32_t>((t_ms % 1000) * 1000000LL));
    fm.odometry.pose.pose.position.x = ox;
    fm.odometry.pose.pose.orientation.w = 1.0;
    fm.lidar_updated = true;
    fm.matches = 120;
    fm.cloud = cloud;
    frame_pub->publish(fm);
    t_ms += 60;
  };
  pubKeepaliveFrame(scan_start);
  pump(30);
  pubKeepaliveFrame(scan_start);
  pump(30);
  const auto lock_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
  while (std::chrono::steady_clock::now() < lock_deadline && last_health.health_mode != Health::MODE_LOCKED) {
    pubKeepaliveFrame(scan_start);
    pump(50);
  }
  EXPECT_EQ(last_health.health_mode, Health::MODE_LOCKED);
  EXPECT_TRUE(last_health.locked);
  EXPECT_NEAR(last_health.recommended_max_vel_mps, 0.0f, 1e-3f);
  const uint64_t map_epoch_after_lock = last_health.map_epoch;
  EXPECT_GE(map_epoch_after_lock, 1u);

  // 3. Trigger a manual candidate (auto_apply=false) at odom_x=0.0 while true pose is (3.2, 4.5),
  //    then drive odom_x -> +1.0 while 2Hz continuous soft pull-back runs!
  //    Verify:
  //      (a) tiny 2Hz soft pull-back does NOT increment map_epoch
  //      (b) continuous soft pull-back does NOT corrupt pending_candidate_'s T_odom_body_ref
  //      (c) apply_candidate snaps cleanly to (3.2 + 1.0, 4.5) = (4.2, 4.5) and increments map_epoch!
  {
    const auto scan_cand = makeScanAt(3.2, 4.5, 0.0);
    // Advance stamp past accum_window_s (0.35s) so previous (2.6, 4.1) frames age out cleanly!
    t_ms += 500;
    pubKeepaliveFrame(scan_cand, 0.0);
    pump(30);
    pubKeepaliveFrame(scan_cand, 0.0);
    pump(30);

    std_msgs::msg::String cmd;
    cmd.data = "{\"action\":\"trigger_match\",\"x\":3.0,\"y\":4.4,\"yaw\":0.0,\"auto_apply\":false}";
    cmd_pub->publish(cmd);
    const auto c_end = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    while (std::chrono::steady_clock::now() < c_end &&
           last_status.find("\"has_pending_candidate\":true") == std::string::npos) {
      pubKeepaliveFrame(scan_cand, 0.0);
      pump(50);
    }
    ASSERT_NE(last_status.find("\"has_pending_candidate\":true"), std::string::npos) << last_status;

    // Now drive forward by dx=+1.0m in odom while continuous soft match runs!
    const auto scan_moved = makeScanAt(4.2, 4.5, 0.0);
    for (int k = 0; k < 4; ++k) {
      t_ms += 120;
      pubKeepaliveFrame(scan_moved, 1.0);
      pump(45);
    }
    EXPECT_EQ(last_health.map_epoch, map_epoch_after_lock)
        << "Tiny 2Hz continuous soft pull-back must NOT increment map_epoch!";

    // Approve the isolated candidate -> must propagate +1.0m from candidate's own ref (3.2 + 1.0 = 4.2)!
    std_msgs::msg::String app_cmd;
    app_cmd.data = "{\"action\":\"apply_candidate\"}";
    cmd_pub->publish(app_cmd);
    pump(60);

    t_ms += 100;
    localization_interfaces::msg::FrontendOdometry po;
    po.instance_id = 1;
    po.epoch = 1;
    po.odometry.header.stamp =
        makeStamp(static_cast<int32_t>(t_ms / 1000), static_cast<uint32_t>((t_ms % 1000) * 1000000LL));
    po.odometry.pose.pose.position.x = 1.0;
    po.odometry.pose.pose.orientation.w = 1.0;
    pred_pub->publish(po);
    pump(60);
    EXPECT_NEAR(last_odom.pose.pose.position.x, 4.2, 0.12);
    EXPECT_NEAR(last_odom.pose.pose.position.y, 4.5, 0.12);
    EXPECT_GT(last_health.map_epoch, map_epoch_after_lock);
  }

  // 4. Decision A1 LiDAR Blackout health transitions: COASTING_IMU (0.15..1.5s) -> LIDAR_BLACKOUT (>1.5s)
  {
    t_ms += 500;
    localization_interfaces::msg::FrontendOdometry po;
    po.instance_id = 1;
    po.epoch = 1;
    po.odometry.header.stamp =
        makeStamp(static_cast<int32_t>(t_ms / 1000), static_cast<uint32_t>((t_ms % 1000) * 1000000LL));
    po.odometry.pose.pose.position.x = 1.1;
    po.odometry.pose.pose.orientation.w = 1.0;
    po.lidar_age_s = 0.55f;
    po.tracking_state = 1;
    pred_pub->publish(po);
    pump(60);
    EXPECT_EQ(last_health.health_mode, Health::MODE_COASTING_IMU);
    EXPECT_NEAR(last_health.recommended_max_vel_mps, 1.2f, 0.05f);

    t_ms += 2000;
    po.odometry.header.stamp =
        makeStamp(static_cast<int32_t>(t_ms / 1000), static_cast<uint32_t>((t_ms % 1000) * 1000000LL));
    po.odometry.pose.pose.position.x = 1.5;
    po.lidar_age_s = 2.20f;
    po.tracking_state = 2;
    pred_pub->publish(po);
    pump(60);
    EXPECT_EQ(last_health.health_mode, Health::MODE_LIDAR_BLACKOUT);
    EXPECT_TRUE(last_health.diverged);
    EXPECT_NEAR(last_health.recommended_max_vel_mps, 0.8f, 0.05f);
    EXPECT_GT(last_health.lidar_age_s, 1.5f);
    // Odometry must keep publishing smoothly during blackout!
    EXPECT_NEAR(last_odom.pose.pose.position.x, 4.7, 0.15);

    // 5. LiDAR returns after 2.2s blackout -> arms immediate blackout_return reloc and recovers MODE_LOCKED!
    const auto scan_return = makeScanAt(4.7, 4.5, 0.0);
    const auto rec_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    while (std::chrono::steady_clock::now() < rec_deadline &&
           last_health.health_mode != Health::MODE_LOCKED) {
      pubKeepaliveFrame(scan_return, 1.5);
      pump(50);
    }
    EXPECT_EQ(last_health.health_mode, Health::MODE_LOCKED);
    EXPECT_TRUE(last_health.locked);
    EXPECT_FALSE(last_health.diverged);
    EXPECT_NEAR(last_health.recommended_max_vel_mps, 0.0f, 1e-3f);
  }

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(work_dir);
}
