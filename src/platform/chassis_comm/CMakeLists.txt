cmake_minimum_required(VERSION 3.16)
project(chassis_comm VERSION 2.0.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(localization_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(chassis_protocol STATIC src/protocol_v2.cpp)
set_target_properties(chassis_protocol PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(chassis_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(chassis_comm_component SHARED src/chassis_comm_node.cpp)
target_link_libraries(chassis_comm_component chassis_protocol yaml-cpp)
ament_target_dependencies(chassis_comm_component
  rclcpp rclcpp_components geometry_msgs localization_interfaces nav_msgs std_msgs
)
rclcpp_components_register_nodes(chassis_comm_component "chassis_comm::ChassisCommNode")

add_executable(chassis_comm_node src/main.cpp)
target_link_libraries(chassis_comm_node chassis_comm_component)
ament_target_dependencies(chassis_comm_node rclcpp)

install(TARGETS chassis_protocol chassis_comm_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS chassis_comm_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_protocol_v2 test/test_protocol_v2.cpp)
  target_link_libraries(test_protocol_v2 chassis_protocol)
endif()

ament_package()
