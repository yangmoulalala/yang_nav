#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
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

  auto pump = [&](int ms) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while (std::chrono::steady_clock::now() < end) {
      odom_pub->publish(makeOdom(4.44, 7.37, 0.35));
      exec.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  };
  pump(250);
  ASSERT_FALSE(last_status.empty());
  EXPECT_NE(last_status.find("RMUC2027_V1.0.0_terrain"), std::string::npos) << last_status;

  // Set a goal first so we also verify hot-reload clears stale old-map goals
  std_msgs::msg::String goal_cmd;
  goal_cmd.data = "{\"action\":\"set_goal\",\"x\":10.0,\"y\":7.0}";
  cmd_json_pub->publish(goal_cmd);
  pump(150);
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
  pump(250);

  ASSERT_FALSE(last_status.empty());
  EXPECT_NE(last_status.find("RMUL2027_3V3_V1.0.0_terrain"), std::string::npos) << last_status;
  EXPECT_NE(last_status.find("\"has\":false"), std::string::npos) << "Hot-reload must clear stale old-map goal!";
}
