#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "pnav_localization/localizer_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<pnav_localization::LocalizerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
