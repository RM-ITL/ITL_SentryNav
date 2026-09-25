cmake_minimum_required(VERSION 3.5)
project(pb_nav2_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

ament_auto_add_library(pb_back_up_frees_space_behavior SHARED
  src/behaviors/back_up_free_space.cpp
)

ament_auto_add_library(pb_nav2_costmap_layers SHARED
  src/layers/intensity_voxel_layer.cpp
)

if(BUILD_TESTING)
  add_executable(costmap_test_node test/costmap_test_node.cpp)
  ament_target_dependencies(costmap_test_node nav2_costmap_2d rclcpp)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(back_up_free_space_test test/back_up_free_space_test.cpp)
  target_link_libraries(back_up_free_space_test pb_back_up_frees_space_behavior)
  ament_target_dependencies(back_up_free_space_test nav2_behaviors nav2_costmap_2d nav2_msgs)
  # A 批（task-2026-09-14-near-cloud-software.md §3 A2）：消费时逐点有效期判定。
  ament_add_gtest(point_expiry_test test/point_expiry_test.cpp)
  target_include_directories(point_expiry_test PRIVATE include)
  ament_target_dependencies(point_expiry_test sensor_msgs)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

pluginlib_export_plugin_description_file(nav2_core behavior_plugin.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

ament_auto_package()
