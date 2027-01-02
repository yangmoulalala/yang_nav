#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <limits>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <system_error>
#include <thread>
#include <vector>

#include "sentry_nav_core/nav_node.hpp"

namespace {

class RclcppGuard {
 public:
  RclcppGuard() {
    if (!rclcpp::ok()) rclcpp::init(0, nullptr);
  }
  ~RclcppGuard() {
    if (rclcpp::ok()) rclcpp::shutdown();
  }
};

struct TempCleanup {
  std::filesystem::path file;
  std::filesystem::path dir;
  ~TempCleanup() {
    std::error_code ec;
    if (!file.empty()) std::filesystem::remove(file, ec);
    if (!dir.empty()) std::filesystem::remove_all(dir, ec);
  }
};

std::string writeTempConfig(const std::string& filename, const std::string& body) {
  const auto path = std::filesystem::temp_directory_path() / filename;
  std::ofstream ofs(path);
  ofs << body;
  return path.string();
}

nav_msgs::msg::Odometry makeOdom(double x, double y, double z = 0.05) {
  nav_msgs::msg::Odometry m;
  m.header.frame_id = "map";
  m.child_frame_id = "gimbal_nav";
  m.pose.pose.position.x = x;
  m.pose.pose.position.y = y;
  m.pose.pose.position.z = z;
  m.pose.pose.orientation.w = 1.0;
  return m;
}

bool isZeroTwist(const geometry_msgs::msg::Twist& tw) {
  return std::abs(tw.linear.x) < 1e-6 && std::abs(tw.linear.y) < 1e-6 && std::abs(tw.angular.z) < 1e-6;
}

double twistSpeed(const geometry_msgs::msg::Twist& tw) {
  return std::hypot(tw.linear.x, tw.linear.y);
}

}  // namespace

TEST(NavNodeTest, UnreceivedOdomPublishesExplicitZeroAndPreservesGoalUntilFreshOdomArrives) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "sentry_nav_node_test_init";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempConfig(
      "sentry_nav_node_test_init.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "arena:\n"
      "  length_m: 8.0\n"
      "  width_m: 6.0\n"
      "controller:\n"
      "  odom_timeout_s: 0.25\n");
  TempCleanup cleanup{cfg_path, session_dir};

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto nav_node = std::make_shared<sentry_nav_core::NavNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("nav_node_init_tester");

  std::vector<geometry_msgs::msg::Twist> cmds;
  std::vector<bool> lock_flags;
  std::vector<std::string> statuses;
  auto cmd_sub = tester->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 50, [&](const geometry_msgs::msg::Twist::SharedPtr m) { cmds.push_back(*m); });
  auto lock_sub = tester->create_subscription<std_msgs::msg::Bool>(
      "/chassis/pause_tx", 50, [&](const std_msgs::msg::Bool::SharedPtr m) { lock_flags.push_back(m->data); });
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/nav/status_json", 20, [&](const std_msgs::msg::String::SharedPtr m) { statuses.push_back(m->data); });

  auto goal_pub = tester->create_publisher<geometry_msgs::msg::PointStamped>("/nav/goal_xy", 10);
  auto odom_pub = tester->create_publisher<nav_msgs::msg::Odometry>("/localization/odometry", 20);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(nav_node);
  exec.add_node(tester);

  auto pump = [&](int ms) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  };

  const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < disc_end &&
         (goal_pub->get_subscription_count() == 0 || odom_pub->get_subscription_count() == 0 ||
          cmd_sub->get_publisher_count() == 0 || lock_sub->get_publisher_count() == 0 ||
          status_sub->get_publisher_count() == 0)) {
    pump(10);
  }
  ASSERT_GT(goal_pub->get_subscription_count(), 0U);
  ASSERT_GT(odom_pub->get_subscription_count(), 0U);
  ASSERT_GT(cmd_sub->get_publisher_count(), 0U);
  ASSERT_GT(lock_sub->get_publisher_count(), 0U);
  ASSERT_GT(status_sub->get_publisher_count(), 0U);
  cmds.clear();
  lock_flags.clear();
  statuses.clear();

  geometry_msgs::msg::PointStamped goal;
  goal.header.frame_id = "map";
  goal.point.x = 5.0;
  goal.point.y = 3.0;
  goal_pub->publish(goal);
  pump(250);

  ASSERT_FALSE(cmds.empty());
  for (const auto& tw : cmds) {
    EXPECT_TRUE(isZeroTwist(tw));
  }
  ASSERT_FALSE(lock_flags.empty());
  EXPECT_FALSE(lock_flags.back());
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"IDLE\""), std::string::npos);
  EXPECT_NE(statuses.back().find("\"goal\":{\"has\":true,\"x\":5.000,\"y\":3.000"), std::string::npos);

  cmds.clear();
  statuses.clear();
  odom_pub->publish(makeOdom(1.0, 3.0));
  pump(120);

  ASSERT_FALSE(cmds.empty());
  EXPECT_GT(twistSpeed(cmds.back()), 0.1);
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"NAVIGATING\""), std::string::npos);
  EXPECT_NE(statuses.back().find("\"goal\":{\"has\":true,\"x\":5.000,\"y\":3.000"), std::string::npos);
}

TEST(NavNodeTest, StaleOdomZerosCmdVelPreservesAndUpdatesGoalAndResumesOnFreshOdom) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "sentry_nav_node_test_stale";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempConfig(
      "sentry_nav_node_test_stale.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "arena:\n"
      "  length_m: 8.0\n"
      "  width_m: 6.0\n"
      "controller:\n"
      "  odom_timeout_s: 0.50\n");
  TempCleanup cleanup{cfg_path, session_dir};

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  opts.append_parameter_override("odom_timeout_s", 0.15);
  auto nav_node = std::make_shared<sentry_nav_core::NavNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("nav_node_stale_tester");

  std::vector<geometry_msgs::msg::Twist> cmds;
  std::vector<bool> lock_flags;
  std::vector<std::string> statuses;
  auto cmd_sub = tester->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 50, [&](const geometry_msgs::msg::Twist::SharedPtr m) { cmds.push_back(*m); });
  auto lock_sub = tester->create_subscription<std_msgs::msg::Bool>(
      "/chassis/pause_tx", 50, [&](const std_msgs::msg::Bool::SharedPtr m) { lock_flags.push_back(m->data); });
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/nav/status_json", 20, [&](const std_msgs::msg::String::SharedPtr m) { statuses.push_back(m->data); });

  auto goal_pub = tester->create_publisher<geometry_msgs::msg::PointStamped>("/nav/goal_xy", 10);
  auto cmd_json_pub = tester->create_publisher<std_msgs::msg::String>("/nav/command_json", 10);
  auto odom_pub = tester->create_publisher<nav_msgs::msg::Odometry>("/localization/odometry", 20);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(nav_node);
  exec.add_node(tester);

  auto pump = [&](int ms, bool keep_odom = false) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      if (keep_odom) odom_pub->publish(makeOdom(1.0, 3.0));
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };

  const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < disc_end &&
         (goal_pub->get_subscription_count() == 0 || cmd_json_pub->get_subscription_count() == 0 ||
          odom_pub->get_subscription_count() == 0 || cmd_sub->get_publisher_count() == 0 ||
          lock_sub->get_publisher_count() == 0 || status_sub->get_publisher_count() == 0)) {
    pump(10, false);
  }
  ASSERT_GT(goal_pub->get_subscription_count(), 0U);
  ASSERT_GT(cmd_json_pub->get_subscription_count(), 0U);
  ASSERT_GT(odom_pub->get_subscription_count(), 0U);
  ASSERT_GT(cmd_sub->get_publisher_count(), 0U);
  ASSERT_GT(lock_sub->get_publisher_count(), 0U);
  ASSERT_GT(status_sub->get_publisher_count(), 0U);
  cmds.clear();
  lock_flags.clear();
  statuses.clear();

  geometry_msgs::msg::PointStamped goal;
  goal.header.frame_id = "map";
  goal.point.x = 5.0;
  goal.point.y = 3.0;
  goal_pub->publish(goal);
  pump(120, true);
  ASSERT_FALSE(cmds.empty());
  EXPECT_GT(twistSpeed(cmds.back()), 0.1);

  // Stop odom > 0.15s timeout -> cmd_vel must return to explicit zero and stay zero even on goal update
  pump(220, false);
  cmds.clear();
  statuses.clear();
  lock_flags.clear();

  std_msgs::msg::String new_goal;
  new_goal.data = "{\"action\":\"set_goal\",\"x\":6.0,\"y\":2.0}";
  cmd_json_pub->publish(new_goal);
  pump(160, false);

  ASSERT_FALSE(cmds.empty());
  for (const auto& tw : cmds) {
    EXPECT_TRUE(isZeroTwist(tw));
  }
  ASSERT_FALSE(lock_flags.empty());
  EXPECT_FALSE(lock_flags.back());
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"IDLE\""), std::string::npos);
  EXPECT_NE(statuses.back().find("\"goal\":{\"has\":true,\"x\":6.000,\"y\":2.000"), std::string::npos);

  // Fresh odom resumes (without LiDAR clouds) -> navigation continues toward preserved goal (6.0, 2.0)
  cmds.clear();
  statuses.clear();
  pump(140, true);
  ASSERT_FALSE(cmds.empty());
  EXPECT_GT(twistSpeed(cmds.back()), 0.1);
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"NAVIGATING\""), std::string::npos);
  EXPECT_NE(statuses.back().find("\"goal\":{\"has\":true,\"x\":6.000,\"y\":2.000"), std::string::npos);
}

TEST(NavNodeTest, FoldStateFaultAndGoalValidWorkOverRosTopics) {
  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "sentry_nav_node_test_fold";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempConfig(
      "sentry_nav_node_test_fold.yaml",
      "switches:\n"
      "  use_prior_terrain_map: false\n"
      "arena:\n"
      "  length_m: 8.0\n"
      "  width_m: 6.0\n"
      "passage:\n"
      "  require_fold_feedback: true\n"
      "  fold_state_timeout_s: 0.50\n"
      "controller:\n"
      "  odom_timeout_s: 0.50\n");
  TempCleanup cleanup{cfg_path, session_dir};

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto nav_node = std::make_shared<sentry_nav_core::NavNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("nav_node_fold_tester");

  std::vector<geometry_msgs::msg::Twist> cmds;
  std::vector<std::string> statuses;
  auto cmd_sub = tester->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 50, [&](const geometry_msgs::msg::Twist::SharedPtr m) { cmds.push_back(*m); });
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/nav/status_json", 20, [&](const std_msgs::msg::String::SharedPtr m) { statuses.push_back(m->data); });

  auto goal_pub = tester->create_publisher<geometry_msgs::msg::PointStamped>("/nav/goal_xy", 10);
  auto goal_valid_pub = tester->create_publisher<std_msgs::msg::Bool>("/chassis/goal_valid", 10);
  auto fold_pub = tester->create_publisher<std_msgs::msg::UInt8>("/chassis/fold_state", 10);
  auto cmd_json_pub = tester->create_publisher<std_msgs::msg::String>("/nav/command_json", 10);
  auto odom_pub = tester->create_publisher<nav_msgs::msg::Odometry>("/localization/odometry", 20);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(nav_node);
  exec.add_node(tester);

  auto pump = [&](int ms, uint8_t fold_val) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      odom_pub->publish(makeOdom(2.0, 2.0));
      std_msgs::msg::UInt8 fm;
      fm.data = fold_val;
      fold_pub->publish(fm);
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };

  const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < disc_end &&
         (goal_pub->get_subscription_count() == 0 || goal_valid_pub->get_subscription_count() == 0 ||
          fold_pub->get_subscription_count() == 0 || odom_pub->get_subscription_count() == 0 ||
          cmd_sub->get_publisher_count() == 0 || status_sub->get_publisher_count() == 0)) {
    pump(10, sentry_nav_core::FOLD_UNFOLDED);
  }
  ASSERT_GT(fold_pub->get_subscription_count(), 0U);
  ASSERT_GT(goal_valid_pub->get_subscription_count(), 0U);

  // 1. MCU goal (0.0, 0.0) with goal_valid=1 must unconditionally servo!
  geometry_msgs::msg::PointStamped origin_goal;
  origin_goal.header.frame_id = "map";
  origin_goal.point.x = 0.0;
  origin_goal.point.y = 0.0;
  goal_pub->publish(origin_goal);
  std_msgs::msg::Bool gv;
  gv.data = true;
  goal_valid_pub->publish(gv);
  cmds.clear();
  statuses.clear();
  pump(160, sentry_nav_core::FOLD_UNFOLDED);
  ASSERT_FALSE(cmds.empty());
  EXPECT_GT(twistSpeed(cmds.back()), 0.1);
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"NAVIGATING\""), std::string::npos);

  // 2. MCU fold_state == FAULT (4) -> zero cmd_vel & FOLD_FAULT status
  cmds.clear();
  statuses.clear();
  pump(160, sentry_nav_core::FOLD_FAULT);
  ASSERT_FALSE(cmds.empty());
  EXPECT_TRUE(isZeroTwist(cmds.back()));
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"FOLD_FAULT\""), std::string::npos);
  EXPECT_NE(statuses.back().find("\"fold_fault_active\":true"), std::string::npos);

  // 3. MCU recovers to UNFOLDED (0) -> resumes navigating
  cmds.clear();
  statuses.clear();
  pump(160, sentry_nav_core::FOLD_UNFOLDED);
  ASSERT_FALSE(cmds.empty());
  EXPECT_GT(twistSpeed(cmds.back()), 0.1);

  // 4. MCU goal_valid drops to false -> clears MCU goal -> IDLE!
  gv.data = false;
  goal_valid_pub->publish(gv);
  cmds.clear();
  statuses.clear();
  pump(160, sentry_nav_core::FOLD_UNFOLDED);
  ASSERT_FALSE(cmds.empty());
  EXPECT_TRUE(isZeroTwist(cmds.back()));
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"IDLE\""), std::string::npos);

  // 5. WebUI manual goal via /nav/command_json must NOT be wiped by MCU goal_valid=false
  std_msgs::msg::String web_goal;
  web_goal.data = "{\"action\":\"set_goal\",\"x\":5.0,\"y\":2.0}";
  cmd_json_pub->publish(web_goal);
  goal_valid_pub->publish(gv);
  cmds.clear();
  statuses.clear();
  pump(160, sentry_nav_core::FOLD_UNFOLDED);
  ASSERT_FALSE(cmds.empty());
  EXPECT_GT(twistSpeed(cmds.back()), 0.1);

  // 6. Repeated unchanged MCU /nav/goal_xy stream must NOT clobber explicit WebUI set_goal or clear_goal,
  //    while a genuinely changed MCU goal MUST immediately take over.
  geometry_msgs::msg::PointStamped mcu_const;
  mcu_const.header.frame_id = "map";
  mcu_const.point.x = 1.0;
  mcu_const.point.y = 1.0;
  gv.data = true;
  goal_valid_pub->publish(gv);
  goal_pub->publish(mcu_const);
  pump(120, sentry_nav_core::FOLD_UNFOLDED);

  // Operator sets a manual WebUI goal (6.0, 2.0) while MCU keeps repeating (1.0, 1.0).
  web_goal.data = "{\"action\":\"set_goal\",\"x\":6.0,\"y\":2.0}";
  cmd_json_pub->publish(web_goal);
  statuses.clear();
  for (int i = 0; i < 6; ++i) {
    goal_pub->publish(mcu_const);
    pump(25, sentry_nav_core::FOLD_UNFOLDED);
  }
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"x\":6.000"), std::string::npos);

  // Operator clears goal while MCU keeps repeating (1.0, 1.0) -> stays IDLE.
  std_msgs::msg::String clear_goal;
  clear_goal.data = "{\"action\":\"clear_goal\"}";
  cmd_json_pub->publish(clear_goal);
  statuses.clear();
  for (int i = 0; i < 6; ++i) {
    goal_pub->publish(mcu_const);
    pump(25, sentry_nav_core::FOLD_UNFOLDED);
  }
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"IDLE\""), std::string::npos);

  // MCU sends a genuinely NEW goal (0.5, 3.5) -> immediately overrides and navigates!
  geometry_msgs::msg::PointStamped mcu_new;
  mcu_new.header.frame_id = "map";
  mcu_new.point.x = 0.5;
  mcu_new.point.y = 3.5;
  goal_pub->publish(mcu_new);
  statuses.clear();
  pump(160, sentry_nav_core::FOLD_UNFOLDED);
  ASSERT_FALSE(statuses.empty());
  EXPECT_NE(statuses.back().find("\"nav_state\":\"NAVIGATING\""), std::string::npos);
  EXPECT_NE(statuses.back().find("\"x\":0.500"), std::string::npos);
}

TEST(NavNodeTest, HotReloadMapReplacesTerrainBinAndStaticObstacles) {
  const std::string rmuc_terrain = std::filesystem::absolute("maps/rmuc/RMUC2027_V1.0.0_terrain/terrain.bin").string();
  const std::string rmul_terrain = std::filesystem::absolute("maps/rmul/RMUL2027_3V3_V1.0.0_terrain/terrain.bin").string();
  if (!std::filesystem::exists(rmuc_terrain) || !std::filesystem::exists(rmul_terrain)) {
    GTEST_SKIP() << "RMUC/RMUL terrain.bin not present";
  }

  RclcppGuard guard;
  const auto session_dir = std::filesystem::temp_directory_path() / "sentry_nav_node_test_hot_reload";
  std::filesystem::remove_all(session_dir);
  const std::string cfg_path = writeTempConfig(
      "sentry_nav_node_test_hot_reload.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "arena:\n"
      "  length_m: 28.0\n"
      "  width_m: 15.0\n"
      "  terrain_file: " + rmuc_terrain + "\n"
      "controller:\n"
      "  odom_timeout_s: 0.50\n");
  TempCleanup cleanup{cfg_path, session_dir};

  rclcpp::NodeOptions opts;
  opts.append_parameter_override("navigation_config", cfg_path);
  opts.append_parameter_override("session_dir", session_dir.string());
  auto nav_node = std::make_shared<sentry_nav_core::NavNode>(opts);
  auto tester = std::make_shared<rclcpp::Node>("nav_node_hot_reload_tester");

  std::string last_status;
  auto status_sub = tester->create_subscription<std_msgs::msg::String>(
      "/nav/status_json", 20, [&](const std_msgs::msg::String::SharedPtr m) { last_status = m->data; });
  auto cmd_json_pub = tester->create_publisher<std_msgs::msg::String>("/nav/command_json", 10);
  auto odom_pub = tester->create_publisher<nav_msgs::msg::Odometry>("/localization/odometry", 20);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(nav_node);
  exec.add_node(tester);

  auto wait_dds = [&](int ms) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end &&
           (status_sub->get_publisher_count() == 0 || cmd_json_pub->get_subscription_count() == 0 ||
            odom_pub->get_subscription_count() == 0)) {
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };
  wait_dds(2000);
  auto pump_until = [&](int max_ms, const auto& pred) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(max_ms);
    while (std::chrono::steady_clock::now() < end && !pred()) {
      odom_pub->publish(makeOdom(4.44, 7.37, 0.35));
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };
  pump_until(1500, [&] { return !last_status.empty(); });
  ASSERT_FALSE(last_status.empty());
  EXPECT_NE(last_status.find("RMUC2027_V1.0.0_terrain"), std::string::npos) << last_status;

  // Set a goal first so we also verify hot-reload clears stale old-map goals
  std_msgs::msg::String goal_cmd;
  goal_cmd.data = "{\"action\":\"set_goal\",\"x\":10.0,\"y\":7.0}";
  cmd_json_pub->publish(goal_cmd);
  pump_until(1200, [&] { return last_status.find("\"has\":true") != std::string::npos; });
  EXPECT_NE(last_status.find("\"has\":true"), std::string::npos);

  // Swap config YAML to RMUL and hot-reload
  writeTempConfig(
      "sentry_nav_node_test_hot_reload.yaml",
      "switches:\n"
      "  use_prior_terrain_map: true\n"
      "arena:\n"
      "  length_m: 8.0\n"
      "  width_m: 12.0\n"
      "  terrain_file: " + rmul_terrain + "\n"
      "controller:\n"
      "  odom_timeout_s: 0.50\n");
  last_status.clear();
  std_msgs::msg::String rel_cmd;
  rel_cmd.data = "{\"action\":\"reload_map\"}";
  cmd_json_pub->publish(rel_cmd);
  pump_until(1500, [&] {
    return last_status.find("RMUL2027_3V3_V1.0.0_terrain") != std::string::npos;
  });

  ASSERT_FALSE(last_status.empty());
  EXPECT_NE(last_status.find("RMUL2027_3V3_V1.0.0_terrain"), std::string::npos) << last_status;
  EXPECT_NE(last_status.find("\"has\":false"), std::string::npos) << "Hot-reload must clear stale old-map goal!";
}

namespace {

builtin_interfaces::msg::Time makeStamp(double t_s) {
  builtin_interfaces::msg::Time st;
  const int64_t total_ns = static_cast<int64_t>(std::llround(t_s * 1e9));
  st.sec = static_cast<int32_t>(total_ns / 1000000000LL);
  st.nanosec = static_cast<uint32_t>(total_ns % 1000000000LL);
  return st;
}

Eigen::Isometry3d makeRealMid360Extrinsic() {
  // Matches real robot URDF / hardware.yaml gimbal_nav -> mid360_link extrinsic:
  // t = [0.0558, -0.1636, 0.1366], roll = -15 deg, pitch = 0 deg, yaw = 180 deg.
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(0.0558, -0.1636, 0.1366);
  const double roll = -15.0 * M_PI / 180.0;
  const double yaw = M_PI;
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
                   .toRotationMatrix();
  return T;
}

Eigen::Isometry3d evalSpinningMotionPose(double t_s, double t0_s,
                                         const Eigen::Vector3d& p0,
                                         const Eigen::Vector3d& vel,
                                         double yaw0, double omega_z,
                                         double pitch_amp = 0.0) {
  const double dt = t_s - t0_s;
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = p0 + vel * dt;
  const double yaw = yaw0 + omega_z * dt;
  const double pitch = pitch_amp * std::sin(2.0 * dt);
  T.linear() = (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()))
                   .toRotationMatrix();
  return T;
}

sensor_msgs::msg::PointField makePointField(const std::string& name, uint32_t offset, uint8_t datatype) {
  sensor_msgs::msg::PointField f;
  f.name = name;
  f.offset = offset;
  f.datatype = datatype;
  f.count = 1;
  return f;
}

struct SyntheticWallCloud {
  sensor_msgs::msg::PointCloud2 msg;
  std::vector<Eigen::Vector3d> ground_truth_odom;
};

SyntheticWallCloud buildRollingWallCloud(double stamp_s,
                                         double t0_s,
                                         const Eigen::Vector3d& p0,
                                         const Eigen::Vector3d& vel,
                                         double yaw0,
                                         double omega_z,
                                         const Eigen::Isometry3d& T_gc,
                                         size_t num_pts,
                                         double wall_x_odom,
                                         const std::string& time_field_name,
                                         uint8_t time_datatype,
                                         double time_unit_scale_from_s,
                                         bool negative_end_stamped = false) {
  SyntheticWallCloud out;
  out.msg.header.stamp = makeStamp(stamp_s);
  out.msg.header.frame_id = "mid360_link";
  out.msg.height = 1;
  out.msg.width = static_cast<uint32_t>(num_pts);
  out.msg.is_bigendian = false;
  out.msg.is_dense = true;

  out.msg.fields.push_back(makePointField("x", 0, sensor_msgs::msg::PointField::FLOAT32));
  out.msg.fields.push_back(makePointField("y", 4, sensor_msgs::msg::PointField::FLOAT32));
  out.msg.fields.push_back(makePointField("z", 8, sensor_msgs::msg::PointField::FLOAT32));
  const bool has_time = !time_field_name.empty();
  if (has_time) {
    out.msg.fields.push_back(makePointField(time_field_name, 12, time_datatype));
    out.msg.point_step = (time_datatype == sensor_msgs::msg::PointField::FLOAT64) ? 20U : 16U;
  } else {
    out.msg.point_step = 12U;
  }
  out.msg.row_step = out.msg.point_step * out.msg.width;
  out.msg.data.resize(out.msg.row_step, 0);
  out.ground_truth_odom.reserve(num_pts);

  constexpr double kScanDurS = 0.100;
  for (size_t i = 0; i < num_pts; ++i) {
    const double frac = (num_pts > 1) ? (static_cast<double>(i) / static_cast<double>(num_pts - 1)) : 0.0;
    const double ot_s = negative_end_stamped ? (-kScanDurS * (1.0 - frac)) : (kScanDurS * frac);
    const double t_pt = stamp_s + ot_s;

    const double wy = -1.5 + 3.0 * frac;
    const double wz = 0.12 + 0.45 * static_cast<double>((i * 17) % 100) / 100.0;
    const Eigen::Vector3d p_odom(wall_x_odom, wy, wz);
    out.ground_truth_odom.push_back(p_odom);

    const Eigen::Isometry3d T_og = evalSpinningMotionPose(t_pt, t0_s, p0, vel, yaw0, omega_z);
    const Eigen::Vector3d p_cloud = (T_og * T_gc).inverse() * p_odom;

    uint8_t* ptr = out.msg.data.data() + i * out.msg.point_step;
    const float fx = static_cast<float>(p_cloud.x());
    const float fy = static_cast<float>(p_cloud.y());
    const float fz = static_cast<float>(p_cloud.z());
    std::memcpy(ptr + 0, &fx, sizeof(float));
    std::memcpy(ptr + 4, &fy, sizeof(float));
    std::memcpy(ptr + 8, &fz, sizeof(float));

    if (has_time) {
      const double raw_val = ot_s * time_unit_scale_from_s;
      if (time_datatype == sensor_msgs::msg::PointField::UINT32) {
        const uint32_t u = static_cast<uint32_t>(std::max<long long>(0LL, std::llround(raw_val)));
        std::memcpy(ptr + 12, &u, sizeof(uint32_t));
      } else if (time_datatype == sensor_msgs::msg::PointField::FLOAT32) {
        const float ft = static_cast<float>(raw_val);
        std::memcpy(ptr + 12, &ft, sizeof(float));
      } else if (time_datatype == sensor_msgs::msg::PointField::FLOAT64) {
        std::memcpy(ptr + 12, &raw_val, sizeof(double));
      }
    }
  }
  return out;
}

}  // namespace

TEST(NavNodeDeskewTest, PerPointDeskewEliminatesSpinAndTranslationSmearWithExtrinsic) {
  const double t0 = 1000.000;
  const Eigen::Vector3d p0(0.0, 0.0, 0.15);
  const Eigen::Vector3d vel(-1.5, -0.4, 0.0);  // Matches G#13 westward accel + rapid turret spin
  const double yaw0 = 0.25;
  const double omega_z = 4.0;  // 4.0 rad/s rapid turret spin
  const double wall_x = 2.50;
  const Eigen::Isometry3d T_gc = makeRealMid360Extrinsic();

  sentry_nav_core::OdomPoseHistory hist;
  for (int k = -40; k <= 40; ++k) {
    const double t = t0 + 0.005 * static_cast<double>(k);  // 200Hz odom
    hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 1);
  }

  const auto syn = buildRollingWallCloud(
      t0, t0, p0, vel, yaw0, omega_z, T_gc, 2000, wall_x,
      "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);

  // Baseline undeskewed error using rigid scan-start pose T_og(t0): must smear heavily in 3D and off wall!
  const Eigen::Isometry3d T_og_start = evalSpinningMotionPose(t0, t0, p0, vel, yaw0, omega_z);
  double max_undeskewed_wall_err = 0.0;
  double max_undeskewed_3d_err = 0.0;
  for (size_t i = 0; i < syn.ground_truth_odom.size(); ++i) {
    const uint8_t* ptr = syn.msg.data.data() + i * syn.msg.point_step;
    float x = 0.f, y = 0.f, z = 0.f;
    std::memcpy(&x, ptr + 0, sizeof(float));
    std::memcpy(&y, ptr + 4, sizeof(float));
    std::memcpy(&z, ptr + 8, sizeof(float));
    const Eigen::Vector3d p_rigid_odom = T_og_start * T_gc * Eigen::Vector3d(x, y, z);
    max_undeskewed_wall_err = std::max(max_undeskewed_wall_err, std::abs(p_rigid_odom.x() - wall_x));
    max_undeskewed_3d_err = std::max(max_undeskewed_3d_err, (p_rigid_odom - syn.ground_truth_odom[i]).norm());
  }
  EXPECT_GT(max_undeskewed_wall_err, 0.45) << "Expected large wall-normal spin smear without deskew";
  EXPECT_GT(max_undeskewed_3d_err, 0.80) << "Expected large 3D spin smear without deskew";

  // Deskewed result must collapse smear to < 0.02m in full 3D and use scan-end reference pose!
  const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(
      syn.msg, T_gc, hist, T_og_start, true);
  ASSERT_EQ(res.status, sentry_nav_core::DeskewStatus::DESKEWED);
  ASSERT_TRUE(res.has_ref_pose);
  ASSERT_NE(res.points_in_gimbal, nullptr);
  ASSERT_EQ(res.points_in_gimbal->size(), syn.ground_truth_odom.size());
  EXPECT_NEAR(res.t_ref_s, t0 + 0.100, 1e-4);
  EXPECT_LE(res.occupied_bins, 105U);
  EXPECT_EQ(res.clamped_offset_count, 0U);

  double max_deskew_3d_err = 0.0;
  double max_deskew_wall_err = 0.0;
  for (size_t i = 0; i < res.points_in_gimbal->size(); ++i) {
    const Eigen::Vector3d p_odom = res.T_odom_gimbal_ref * (*res.points_in_gimbal)[i].cast<double>();
    ASSERT_TRUE(p_odom.allFinite());
    max_deskew_3d_err = std::max(max_deskew_3d_err, (p_odom - syn.ground_truth_odom[i]).norm());
    max_deskew_wall_err = std::max(max_deskew_wall_err, std::abs(p_odom.x() - wall_x));
  }
  EXPECT_LT(max_deskew_3d_err, 0.02) << "Deskewed 3D error must stay < 2cm";
  EXPECT_LT(max_deskew_wall_err, 0.02) << "Deskewed wall-plane residual must stay < 2cm";
}

TEST(NavNodeDeskewTest, SupportsFloatTimeSecondsMillisecondsAndNanoseconds) {
  const double t0 = 2000.000;
  const Eigen::Vector3d p0(1.0, -0.5, 0.10);
  const Eigen::Vector3d vel(1.2, 0.6, 0.0);
  const double yaw0 = -0.4;
  const double omega_z = -3.6;
  const double wall_x = 3.50;
  const Eigen::Isometry3d T_gc = makeRealMid360Extrinsic();

  sentry_nav_core::OdomPoseHistory hist;
  for (int k = -40; k <= 40; ++k) {
    const double t = t0 + 0.005 * static_cast<double>(k);
    hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 0);
  }

  struct FormatCase {
    std::string name;
    uint8_t datatype;
    double scale;
    bool neg_end_stamped;
    double stamp_s;
  };
  const std::vector<FormatCase> cases = {
      {"time", sensor_msgs::msg::PointField::FLOAT32, 1.0, false, t0},
      {"time", sensor_msgs::msg::PointField::FLOAT32, 1.0, true, t0 + 0.100},
      {"t", sensor_msgs::msg::PointField::FLOAT32, 1e3, false, t0},
      {"t", sensor_msgs::msg::PointField::FLOAT32, 1e9, false, t0},
  };

  for (const auto& c : cases) {
    const auto syn = buildRollingWallCloud(
        c.stamp_s, t0, p0, vel, yaw0, omega_z, T_gc, 600, wall_x,
        c.name, c.datatype, c.scale, c.neg_end_stamped);
    const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(
        syn.msg, T_gc, hist, Eigen::Isometry3d::Identity(), false);
    ASSERT_EQ(res.status, sentry_nav_core::DeskewStatus::DESKEWED) << "format=" << c.name;
    ASSERT_TRUE(res.has_ref_pose);
    ASSERT_EQ(res.points_in_gimbal->size(), syn.ground_truth_odom.size());
    double max_err = 0.0;
    for (size_t i = 0; i < res.points_in_gimbal->size(); ++i) {
      const Eigen::Vector3d p_odom = res.T_odom_gimbal_ref * (*res.points_in_gimbal)[i].cast<double>();
      max_err = std::max(max_err, (p_odom - syn.ground_truth_odom[i]).norm());
    }
    EXPECT_LT(max_err, 0.02) << "format=" << c.name << " scale=" << c.scale;
  }
}

TEST(NavNodeDeskewTest, BoundedTailExtrapolationCoversSlightlyLaggingOdom) {
  const double t0 = 3000.000;
  const Eigen::Vector3d p0(0.0, 0.0, 0.12);
  const Eigen::Vector3d vel(1.5, 0.0, 0.0);
  const double yaw0 = 0.0;
  const double omega_z = 3.5;
  const double wall_x = 2.50;
  const Eigen::Isometry3d T_gc = makeRealMid360Extrinsic();

  // Odom history stops 12ms before scan end (within <=30ms bounded extrapolation window)
  sentry_nav_core::OdomPoseHistory hist;
  for (int k = -20; k <= 17; ++k) {
    const double t = t0 + 0.005 * static_cast<double>(k);  // up to t0 + 0.085s
    hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 0);
  }
  hist.push(t0 + 0.088, evalSpinningMotionPose(t0 + 0.088, t0, p0, vel, yaw0, omega_z), 0);

  const auto syn = buildRollingWallCloud(
      t0, t0, p0, vel, yaw0, omega_z, T_gc, 800, wall_x,
      "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
  const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(
      syn.msg, T_gc, hist, Eigen::Isometry3d::Identity(), false);

  ASSERT_EQ(res.status, sentry_nav_core::DeskewStatus::DESKEWED);
  EXPECT_NEAR(res.t_ref_s, t0 + 0.100, 1e-4);
  double max_err = 0.0;
  for (size_t i = 0; i < res.points_in_gimbal->size(); ++i) {
    const Eigen::Vector3d p_odom = res.T_odom_gimbal_ref * (*res.points_in_gimbal)[i].cast<double>();
    max_err = std::max(max_err, (p_odom - syn.ground_truth_odom[i]).norm());
  }
  EXPECT_LT(max_err, 0.02);
}

TEST(NavNodeDeskewTest, SafeFallbacksForMissingZeroCorruptedClockMismatchAndEpochJump) {
  const double t0 = 4000.000;
  const Eigen::Vector3d p0(0.0, 0.0, 0.10);
  const Eigen::Vector3d vel(1.2, 0.0, 0.0);
  const double yaw0 = 0.1;
  const double omega_z = 3.8;
  const double wall_x = 2.50;
  const Eigen::Isometry3d T_gc = makeRealMid360Extrinsic();
  const Eigen::Isometry3d T_fallback = evalSpinningMotionPose(t0, t0, p0, vel, yaw0, omega_z);

  sentry_nav_core::OdomPoseHistory hist;
  for (int k = -10; k <= 30; ++k) {
    const double t = t0 + 0.005 * static_cast<double>(k);
    hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 5);
  }

  // 1. Missing time field -> clean rigid pass-through
  {
    const auto syn = buildRollingWallCloud(
        t0, t0, p0, vel, yaw0, omega_z, T_gc, 100, wall_x, "", 0, 1.0);
    const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(syn.msg, T_gc, hist, T_fallback, true);
    EXPECT_EQ(res.status, sentry_nav_core::DeskewStatus::RIGID_NO_TIME_FIELD);
    ASSERT_NE(res.points_in_gimbal, nullptr);
    EXPECT_EQ(res.points_in_gimbal->size(), 100U);
    for (const auto& pt : *res.points_in_gimbal) EXPECT_TRUE(pt.allFinite());
  }

  // 2. All-zero offset_time (e.g. Gazebo GPU LiDAR) -> zero-cost rigid pass-through
  {
    auto syn = buildRollingWallCloud(
        t0, t0, p0, vel, yaw0, omega_z, T_gc, 100, wall_x,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    for (size_t i = 0; i < 100; ++i) {
      const uint32_t z = 0;
      std::memcpy(syn.msg.data.data() + i * syn.msg.point_step + 12, &z, sizeof(uint32_t));
    }
    const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(syn.msg, T_gc, hist, T_fallback, true);
    EXPECT_EQ(res.status, sentry_nav_core::DeskewStatus::RIGID_ZERO_SPAN);
    ASSERT_NE(res.points_in_gimbal, nullptr);
    EXPECT_EQ(res.points_in_gimbal->size(), 100U);
  }

  // 3. Corrupted out-of-range offsets (>0.25s, UINT32_MAX, NaN) mixed with valid scan -> clamped safely, zero NaNs
  {
    auto syn = buildRollingWallCloud(
        t0, t0, p0, vel, yaw0, omega_z, T_gc, 200, wall_x,
        "time", sensor_msgs::msg::PointField::FLOAT32, 1.0);
    const float bad_big = 2.5f;
    const float bad_neg = -1.5f;
    const float bad_nan = std::numeric_limits<float>::quiet_NaN();
    std::memcpy(syn.msg.data.data() + 0 * syn.msg.point_step + 12, &bad_big, sizeof(float));
    std::memcpy(syn.msg.data.data() + 1 * syn.msg.point_step + 12, &bad_neg, sizeof(float));
    std::memcpy(syn.msg.data.data() + 2 * syn.msg.point_step + 12, &bad_nan, sizeof(float));

    const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(syn.msg, T_gc, hist, T_fallback, true);
    ASSERT_EQ(res.status, sentry_nav_core::DeskewStatus::DESKEWED);
    EXPECT_EQ(res.clamped_offset_count, 3U);
    ASSERT_EQ(res.points_in_gimbal->size(), 200U);
    for (const auto& pt : *res.points_in_gimbal) {
      ASSERT_TRUE(pt.allFinite());
    }
    // Uncorrupted points (indices 3..199) still accurately deskewed!
    double max_clean_err = 0.0;
    for (size_t i = 3; i < 200; ++i) {
      const Eigen::Vector3d p_odom = res.T_odom_gimbal_ref * (*res.points_in_gimbal)[i].cast<double>();
      max_clean_err = std::max(max_clean_err, (p_odom - syn.ground_truth_odom[i]).norm());
    }
    EXPECT_LT(max_clean_err, 0.02);
  }

  // 4. All offsets corrupted (>0.25s) -> clean RIGID_BAD_OFFSETS fallback, zero NaNs
  {
    auto syn = buildRollingWallCloud(
        t0, t0, p0, vel, yaw0, omega_z, T_gc, 60, wall_x,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    for (size_t i = 0; i < 60; ++i) {
      const uint32_t bad_ns = 900000000U;  // 0.90s > 0.25s
      std::memcpy(syn.msg.data.data() + i * syn.msg.point_step + 12, &bad_ns, sizeof(uint32_t));
    }
    const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(syn.msg, T_gc, hist, T_fallback, true);
    EXPECT_EQ(res.status, sentry_nav_core::DeskewStatus::RIGID_BAD_OFFSETS);
    ASSERT_EQ(res.points_in_gimbal->size(), 60U);
    for (const auto& pt : *res.points_in_gimbal) EXPECT_TRUE(pt.allFinite());
  }

  // 5. Clock-domain mismatch (>1.0s) -> clean RIGID_NO_ODOM_COVERAGE fallback
  {
    const auto syn = buildRollingWallCloud(
        t0 + 50.0, t0 + 50.0, p0, vel, yaw0, omega_z, T_gc, 100, wall_x,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(syn.msg, T_gc, hist, T_fallback, true);
    EXPECT_EQ(res.status, sentry_nav_core::DeskewStatus::RIGID_NO_ODOM_COVERAGE);
    ASSERT_EQ(res.points_in_gimbal->size(), 100U);
    for (const auto& pt : *res.points_in_gimbal) EXPECT_TRUE(pt.allFinite());
  }

  // 6. Mid-scan odom_epoch jump -> MUST NOT interpolate across jump, falls back cleanly;
  //    subsequent scan strictly inside new epoch resumes deskewing automatically!
  {
    sentry_nav_core::OdomPoseHistory jump_hist;
    const Eigen::Vector3d p_jump(3.0, -2.0, 0.10);
    const double yaw_jump = 1.2;
    for (int k = 0; k <= 10; ++k) {
      const double t = t0 + 0.005 * static_cast<double>(k);  // [t0, t0 + 0.050] epoch 1
      jump_hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 1);
    }
    for (int k = 11; k <= 45; ++k) {
      const double t = t0 + 0.005 * static_cast<double>(k);  // [t0 + 0.055, t0 + 0.225] epoch 2
      jump_hist.push(t, evalSpinningMotionPose(t, t0 + 0.100, p_jump, vel, yaw_jump, omega_z), 2);
    }

    const auto straddling = buildRollingWallCloud(
        t0, t0, p0, vel, yaw0, omega_z, T_gc, 200, wall_x,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    const auto res_jump = sentry_nav_core::deskewPointCloud2ToGimbal(
        straddling.msg, T_gc, jump_hist, T_fallback, true);
    EXPECT_EQ(res_jump.status, sentry_nav_core::DeskewStatus::RIGID_EPOCH_JUMP);
    ASSERT_EQ(res_jump.points_in_gimbal->size(), 200U);
    for (const auto& pt : *res_jump.points_in_gimbal) EXPECT_TRUE(pt.allFinite());

    // Next scan fully inside epoch 2 deskews accurately!
    const auto post_jump = buildRollingWallCloud(
        t0 + 0.100, t0 + 0.100, p_jump, vel, yaw_jump, omega_z, T_gc, 300, 5.50,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    const auto res_post = sentry_nav_core::deskewPointCloud2ToGimbal(
        post_jump.msg, T_gc, jump_hist, Eigen::Isometry3d::Identity(), false);
    ASSERT_EQ(res_post.status, sentry_nav_core::DeskewStatus::DESKEWED);
    double max_err = 0.0;
    for (size_t i = 0; i < res_post.points_in_gimbal->size(); ++i) {
      const Eigen::Vector3d p_odom = res_post.T_odom_gimbal_ref * (*res_post.points_in_gimbal)[i].cast<double>();
      max_err = std::max(max_err, (p_odom - post_jump.ground_truth_odom[i]).norm());
    }
    EXPECT_LT(max_err, 0.02);
  }

  // 7. Unannounced kinematic jump (same odom_epoch before 25Hz health arrives) -> ALSO caught!
  {
    sentry_nav_core::OdomPoseHistory kin_hist;
    for (int k = 0; k <= 10; ++k) {
      const double t = t0 + 0.005 * static_cast<double>(k);
      kin_hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 7);
    }
    for (int k = 11; k <= 25; ++k) {
      const double t = t0 + 0.005 * static_cast<double>(k);
      kin_hist.push(t, evalSpinningMotionPose(t, t0, p0 + Eigen::Vector3d(2.5, 0.0, 0.0), vel, yaw0, omega_z), 7);
    }
    const auto straddling = buildRollingWallCloud(
        t0, t0, p0, vel, yaw0, omega_z, T_gc, 120, wall_x,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    const auto res_kin = sentry_nav_core::deskewPointCloud2ToGimbal(
        straddling.msg, T_gc, kin_hist, T_fallback, true);
    EXPECT_EQ(res_kin.status, sentry_nav_core::DeskewStatus::RIGID_EPOCH_JUMP);
  }

  // 8. Clock rollback (>0.5s rewind, e.g. bag --loop) resets history cleanly and deskews new timeline
  {
    sentry_nav_core::OdomPoseHistory rb_hist;
    for (int k = 0; k <= 20; ++k) {
      const double t = 5000.0 + 0.005 * static_cast<double>(k);
      rb_hist.push(t, evalSpinningMotionPose(t, 5000.0, p0, vel, yaw0, omega_z), 0);
    }
    EXPECT_EQ(rb_hist.size(), 21U);
    for (int k = 0; k <= 25; ++k) {
      const double t = 100.0 + 0.005 * static_cast<double>(k);
      rb_hist.push(t, evalSpinningMotionPose(t, 100.0, p0, vel, yaw0, omega_z), 0);
    }
    EXPECT_EQ(rb_hist.size(), 26U);
    const auto syn_rb = buildRollingWallCloud(
        100.0, 100.0, p0, vel, yaw0, omega_z, T_gc, 200, wall_x,
        "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);
    const auto res_rb = sentry_nav_core::deskewPointCloud2ToGimbal(
        syn_rb.msg, T_gc, rb_hist, Eigen::Isometry3d::Identity(), false);
    ASSERT_EQ(res_rb.status, sentry_nav_core::DeskewStatus::DESKEWED);
    double max_err = 0.0;
    for (size_t i = 0; i < res_rb.points_in_gimbal->size(); ++i) {
      const Eigen::Vector3d p_odom = res_rb.T_odom_gimbal_ref * (*res_rb.points_in_gimbal)[i].cast<double>();
      max_err = std::max(max_err, (p_odom - syn_rb.ground_truth_odom[i]).norm());
    }
    EXPECT_LT(max_err, 0.02);
  }
}

TEST(NavNodeDeskewTest, Bucketed20kPointCloudMeetsRealtimeBudget) {
  const double t0 = 5000.000;
  const Eigen::Vector3d p0(0.0, 0.0, 0.10);
  const Eigen::Vector3d vel(1.5, 0.2, 0.0);
  const double yaw0 = 0.0;
  const double omega_z = 4.0;
  const Eigen::Isometry3d T_gc = makeRealMid360Extrinsic();

  sentry_nav_core::OdomPoseHistory hist;
  for (int k = -10; k <= 30; ++k) {
    const double t = t0 + 0.005 * static_cast<double>(k);
    hist.push(t, evalSpinningMotionPose(t, t0, p0, vel, yaw0, omega_z), 0);
  }

  const auto syn = buildRollingWallCloud(
      t0, t0, p0, vel, yaw0, omega_z, T_gc, 20000, 2.50,
      "offset_time", sensor_msgs::msg::PointField::UINT32, 1e9);

  const auto t_begin = std::chrono::steady_clock::now();
  const auto res = sentry_nav_core::deskewPointCloud2ToGimbal(
      syn.msg, T_gc, hist, Eigen::Isometry3d::Identity(), false);
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_begin).count();

  ASSERT_EQ(res.status, sentry_nav_core::DeskewStatus::DESKEWED);
  ASSERT_EQ(res.points_in_gimbal->size(), 20000U);
  EXPECT_LE(res.occupied_bins, 105U);
  EXPECT_LT(elapsed_ms, 5.0) << "20k-point bucketed deskew took " << elapsed_ms << " ms";
}
