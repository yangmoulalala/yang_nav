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

  exec.remove_node(loc_node);
  exec.remove_node(tester);
  loc_node.reset();
  tester.reset();
  std::filesystem::remove(cfg_path);
  std::filesystem::remove_all(session_dir);
}
