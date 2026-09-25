cmake_minimum_required(VERSION 3.5)
project(terrain_analysis)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(sentry_interfaces REQUIRED)

add_executable(terrainAnalysis src/terrainAnalysis.cpp)
target_include_directories(terrainAnalysis PRIVATE include)
ament_target_dependencies(
  terrainAnalysis
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_filters
  pcl_ros
  pcl_conversions
  sentry_interfaces)

install(TARGETS terrainAnalysis DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# A 批公共过期/字段编码帮助函数导出给 terrain_analysis_ext，避免两份语义漂移。
# 源码布局 include/terrain_analysis/*.hpp 直接安装到 include/，
# 导出目录 install/terrain_analysis/include 与下游 -I 拼接后可找到。
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)
ament_export_dependencies(sentry_interfaces)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # 计划 §3 A1：共享过期/地面有效性帮助函数的单元测试。
  ament_add_gtest(terrain_validity_test test/terrain_validity_test.cpp)
  ament_target_dependencies(
    terrain_validity_test
    rclcpp
    sensor_msgs
    sentry_interfaces)
  target_include_directories(terrain_validity_test PRIVATE include)

  # 计划 §3 A1/A3：真实 terrainAnalysis 进程的节点级反例。
  ament_add_gtest(terrain_node_test test/terrain_node_test.cpp)
  ament_target_dependencies(
    terrain_node_test
    rclcpp
    sensor_msgs
    sentry_interfaces
    ament_index_cpp)
  target_include_directories(terrain_node_test PRIVATE include)

  # C filtered real-node contract: independent fine-cloud pairing, provenance,
  # evidence deadline and fail-closed expiry/missing-input behaviour.
  ament_add_gtest(terrain_filtered_node_test test/terrain_filtered_node_test.cpp)
  ament_target_dependencies(
    terrain_filtered_node_test
    rclcpp
    sensor_msgs
    sentry_interfaces
    ament_index_cpp)
  target_include_directories(terrain_filtered_node_test PRIVATE include)

  # C1/C2/C3 support decisions are kept as an isolated algorithm contract.
  ament_add_gtest(obstacle_support_test test/obstacle_support_test.cpp)
  ament_target_dependencies(
    obstacle_support_test
    rclcpp
    sensor_msgs
    sentry_interfaces)
  target_include_directories(obstacle_support_test PRIVATE include)

  # Offline plan C1/C2/C3 audit, using the production algorithm on real-node
  # diagnostics. Not installed and never connected to a production consumer.
  add_executable(obstacle_support_probe test/obstacle_support_probe.cpp)
  target_include_directories(obstacle_support_probe PRIVATE include)
  ament_target_dependencies(obstacle_support_probe rclcpp sensor_msgs sentry_interfaces)

  # B/C input-pair contract: status watermark, provenance identity and producer TTL.
  ament_add_gtest(obstacle_cloud_input_test test/obstacle_cloud_input_test.cpp)
  ament_target_dependencies(
    obstacle_cloud_input_test
    rclcpp
    sensor_msgs
    sentry_interfaces)
  target_include_directories(obstacle_cloud_input_test PRIVATE include)
endif()

ament_package()
