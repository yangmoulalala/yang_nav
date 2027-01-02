# 构建激光惯性里程计核心库及包含 Livox 支持的 ROS 2 节点。
cmake_minimum_required(VERSION 3.16)
project(frontend VERSION 0.4.0 LANGUAGES CXX)
include(${CMAKE_CURRENT_LIST_DIR}/cmake/Warnings.cmake)

# Keep live LiDAR/IMU processing optimized when colcon is invoked without a build type.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(Threads REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_path(NANOFLANN_INCLUDE_DIR nanoflann.hpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(localization_interfaces REQUIRED)
find_package(livox_ros_driver2 QUIET)
set(_ZLIO_LIVOX_DEP "")
if(livox_ros_driver2_FOUND)
    set(_ZLIO_LIVOX_DEP livox_ros_driver2)
else()
    message(WARNING "livox_ros_driver2 not found; building frontend with PointCloud2 input only (Livox CustomMsg disabled)")
endif()

add_library(zlio
    src/config.cpp
    src/execution.cpp
    src/filter.cpp
    src/geometry.cpp
    src/inertial.cpp
    src/initialization.cpp
    src/input.cpp
    src/map.cpp
    src/observation.cpp
    src/odometry.cpp
    src/plane.cpp
    src/prediction.cpp
    src/preintegration.cpp
    src/registration.cpp
    src/sampling.cpp
    src/state.cpp
    src/trajectory.cpp
    src/uncertainty.cpp
    src/window.cpp
)
set_target_properties(zlio PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(zlio
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE ${NANOFLANN_INCLUDE_DIR}
)
target_compile_features(zlio PUBLIC cxx_std_17)
target_link_libraries(zlio PUBLIC Eigen3::Eigen PRIVATE Threads::Threads OpenMP::OpenMP_CXX)
add_library(zlio::zlio ALIAS zlio)

add_library(zlio_component SHARED apps/node.cpp apps/parameters.cpp apps/input.cpp apps/ros.cpp apps/component.cpp)
target_link_libraries(zlio_component zlio Threads::Threads)
ament_target_dependencies(zlio_component rclcpp rclcpp_components sensor_msgs nav_msgs geometry_msgs std_srvs tf2 tf2_ros
    localization_interfaces ${_ZLIO_LIVOX_DEP})
if(livox_ros_driver2_FOUND)
    target_compile_definitions(zlio_component PUBLIC ZLIO_HAS_LIVOX_MSG=1)
endif()
rclcpp_components_register_nodes(zlio_component "zlio::ros::OdometryNode")

add_executable(zlio_node apps/main.cpp apps/node.cpp apps/parameters.cpp apps/input.cpp
    apps/ros.cpp)
target_link_libraries(zlio_node zlio Threads::Threads)
ament_target_dependencies(zlio_node rclcpp sensor_msgs nav_msgs geometry_msgs std_srvs tf2 tf2_ros
    localization_interfaces ${_ZLIO_LIVOX_DEP})
if(livox_ros_driver2_FOUND)
    target_compile_definitions(zlio_node PRIVATE ZLIO_HAS_LIVOX_MSG=1)
endif()
add_executable(zlio_visualizer apps/visualization.cpp)
target_include_directories(zlio_visualizer PRIVATE include)
target_link_libraries(zlio_visualizer Eigen3::Eigen)
ament_target_dependencies(zlio_visualizer rclcpp sensor_msgs nav_msgs geometry_msgs localization_interfaces)

install(TARGETS zlio_component ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS zlio_node zlio_visualizer DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
ament_export_targets(zlioTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 Threads OpenMP)

# 同时导出纯 C++ 核心目标，消费者无需链接 ROS 节点。
include(CMakePackageConfigHelpers)
configure_package_config_file(cmake/zlioConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/zlioConfig.cmake INSTALL_DESTINATION share/zlio/cmake)
write_basic_package_version_file(${CMAKE_CURRENT_BINARY_DIR}/zlioConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/zlioConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/zlioConfigVersion.cmake DESTINATION share/zlio/cmake)

install(TARGETS zlio EXPORT zlioTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
set(ZLIO_PUBLIC_HEADERS
    include/zlio/config.hpp
    include/zlio/filter.hpp
    include/zlio/inertial.hpp
    include/zlio/initialization.hpp
    include/zlio/input.hpp
    include/zlio/map.hpp
    include/zlio/observation.hpp
    include/zlio/odometry.hpp
    include/zlio/plane.hpp
    include/zlio/prediction.hpp
    include/zlio/sampling.hpp
    include/zlio/state.hpp
    include/zlio/trajectory.hpp
    include/zlio/types.hpp
    include/zlio/voxel.hpp
    include/zlio/window.hpp
)
install(FILES ${ZLIO_PUBLIC_HEADERS} DESTINATION include/zlio)
install(EXPORT zlioTargets NAMESPACE zlio:: DESTINATION share/zlio/cmake)

localization_enable_warnings()

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(frontend_input_timing_test test/input_timing_test.cpp)
    target_link_libraries(frontend_input_timing_test zlio)

    ament_add_gtest(frontend_node_recovery_test test/node_recovery_test.cpp)
    target_include_directories(frontend_node_recovery_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/apps)
    target_link_libraries(frontend_node_recovery_test zlio_component)
    ament_target_dependencies(frontend_node_recovery_test
        rclcpp rcl_interfaces sensor_msgs nav_msgs geometry_msgs tf2_ros localization_interfaces)
endif()

ament_package()
