#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "chassis_comm/chassis_comm_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<chassis_comm::ChassisCommNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
