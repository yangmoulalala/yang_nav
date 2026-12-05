#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "sentry_nav_core/nav_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sentry_nav_core::NavNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
