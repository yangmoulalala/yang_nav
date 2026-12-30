#include <gtest/gtest.h>

#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <localization_interfaces/msg/frontend_frame.hpp>
#include <localization_interfaces/msg/frontend_odometry.hpp>
#include <localization_interfaces/msg/frontend_session.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <thread>
#include <vector>

#include "pnav_localization/localizer_node.hpp"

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
