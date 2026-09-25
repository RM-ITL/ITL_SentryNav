cmake_minimum_required(VERSION 3.5)
project(terrain_analysis_ext)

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
# A 批：共用 terrain_analysis 导出的过期/字段编码帮助函数，避免两套语义漂移。
find_package(terrain_analysis REQUIRED)
find_package(sentry_interfaces REQUIRED)

add_executable(terrainAnalysisExt src/terrainAnalysisExt.cpp)
ament_target_dependencies(
  terrainAnalysisExt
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
  terrain_analysis
  sentry_interfaces)

install(TARGETS terrainAnalysisExt DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(rosgraph_msgs REQUIRED)
  # 计划 §3 A1.5：ext 近场逐成员到期复核与配对拒绝的节点级反例。
  ament_add_gtest(terrain_ext_node_test test/terrain_ext_node_test.cpp)
  ament_target_dependencies(
    terrain_ext_node_test
    rclcpp
    rosgraph_msgs
    sensor_msgs
    sentry_interfaces
    ament_index_cpp
    terrain_analysis)
endif()

ament_package()
