cmake_minimum_required(VERSION 3.16)
project(sentry_nav_core VERSION 2.0.0 LANGUAGES CXX)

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

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(localization_interfaces REQUIRED)

add_library(sentry_nav_engine STATIC
  src/terrain_grid.cpp
  src/local_costmap.cpp
  src/always_plan_astar.cpp
  src/omni_mppi.cpp
  src/nav_engine.cpp
)
set_target_properties(sentry_nav_engine PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(sentry_nav_engine PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(sentry_nav_engine PUBLIC
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  Threads::Threads
  yaml-cpp
)

add_library(sentry_nav_component SHARED
  src/nav_node.cpp
)
target_link_libraries(sentry_nav_component sentry_nav_engine)
ament_target_dependencies(sentry_nav_component
  rclcpp rclcpp_components std_msgs geometry_msgs nav_msgs sensor_msgs tf2 tf2_ros localization_interfaces
)
rclcpp_components_register_nodes(sentry_nav_component "sentry_nav_core::NavNode")

add_executable(sentry_nav_node src/main.cpp)
target_link_libraries(sentry_nav_node sentry_nav_component)
ament_target_dependencies(sentry_nav_node rclcpp)

add_executable(sentry_sim_runner src/sim_runner.cpp)
target_link_libraries(sentry_sim_runner sentry_nav_engine)

add_executable(sentry_nav_benchmark src/nav_benchmark.cpp)
target_link_libraries(sentry_nav_benchmark sentry_nav_engine)

install(TARGETS sentry_nav_engine sentry_nav_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS sentry_nav_node sentry_sim_runner sentry_nav_benchmark
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_nav_engine test/test_nav_engine.cpp
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
  )
  target_link_libraries(test_nav_engine sentry_nav_engine)
  target_compile_definitions(test_nav_engine PRIVATE
    SENTRY_NAV_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../../maps"
  )

  ament_add_gtest(test_nav_node test/test_nav_node.cpp
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../.."
  )
  target_link_libraries(test_nav_node sentry_nav_component)
  target_compile_definitions(test_nav_node PRIVATE
    SENTRY_NAV_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../../../maps"
  )
  ament_target_dependencies(test_nav_node rclcpp std_msgs geometry_msgs nav_msgs localization_interfaces)
endif()

ament_package()
