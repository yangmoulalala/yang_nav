cmake_minimum_required(VERSION 3.16)
project(pnav_localization VERSION 2.0.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
find_path(NANOFLANN_INCLUDE_DIR nanoflann.hpp REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(localization_interfaces REQUIRED)

add_library(pnav_localization_core STATIC
  src/pcd_io.cpp
  src/lowband_matcher.cpp
  src/auto_mapper.cpp
  src/mid_match_relocalizer.cpp
)
set_target_properties(pnav_localization_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(pnav_localization_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${NANOFLANN_INCLUDE_DIR}
)
target_link_libraries(pnav_localization_core PUBLIC
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  Threads::Threads
)

add_library(pnav_localizer_component SHARED
  src/localizer_node.cpp
)
target_link_libraries(pnav_localizer_component
  pnav_localization_core
  yaml-cpp
)
ament_target_dependencies(pnav_localizer_component
  rclcpp rclcpp_components std_msgs std_srvs geometry_msgs nav_msgs
  sensor_msgs tf2 tf2_ros localization_interfaces
)
rclcpp_components_register_nodes(pnav_localizer_component "pnav_localization::LocalizerNode")

add_executable(pnav_localizer_node src/main.cpp)
target_link_libraries(pnav_localizer_node pnav_localizer_component)
ament_target_dependencies(pnav_localizer_node rclcpp)

add_executable(pnav_match_cli src/match_cli.cpp)
target_link_libraries(pnav_match_cli pnav_localization_core)

install(TARGETS pnav_localization_core pnav_localizer_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS pnav_localizer_node pnav_match_cli
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_lowband_matcher test/test_lowband_matcher.cpp)
  target_link_libraries(test_lowband_matcher pnav_localization_core)
  ament_add_gtest(test_localizer_node test/test_localizer_node.cpp)
  target_link_libraries(test_localizer_node pnav_localizer_component)
  ament_target_dependencies(test_localizer_node
    rclcpp localization_interfaces nav_msgs tf2_msgs
  )
endif()

ament_package()
