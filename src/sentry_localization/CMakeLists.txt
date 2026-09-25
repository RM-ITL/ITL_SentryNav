cmake_minimum_required(VERSION 3.8)
project(sentry_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
# A 批（task-2026-09-14-near-cloud-software.md §3 A2）：有最终消费检查的 SLAM 适配。
find_package(sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
# slam_toolbox 导出清单里的 sync/toolbox_common/kartoSlamToolbox 是裸库名（无 imported
# target，-l 也不搜索 /opt/ros/humble/lib），用 find_library 取绝对路径。
find_library(SYNC_SLAM_TOOLBOX_LIB sync_slam_toolbox REQUIRED)
find_library(TOOLBOX_COMMON_LIB toolbox_common REQUIRED)
find_library(KARTO_SLAM_TOOLBOX_LIB kartoSlamToolbox REQUIRED)

set(dependencies
  rclcpp
  nav_msgs
  geometry_msgs
  sentry_interfaces
  std_msgs
  std_srvs
  tf2
  tf2_ros
  tf2_geometry_msgs
  sensor_msgs
  message_filters
)

set(slam_adapter_dependencies
  ${dependencies}
  slam_toolbox
)

add_library(${PROJECT_NAME}_core
  src/localization_contract.cpp
  src/divergence_detector.cpp
  src/pose_adapter_math.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}_core ${dependencies})

add_executable(pose_adapter_node
  src/pose_adapter_node.cpp
  src/pose_adapter_main.cpp
)
target_link_libraries(pose_adapter_node ${PROJECT_NAME}_core)
ament_target_dependencies(pose_adapter_node ${dependencies})

# A 批：ExpiringSlamToolbox 适配器（真实采纳点检查，订阅 ExpiringLaserScan）。
add_executable(expiring_slam_toolbox
  src/expiring_slam_toolbox.cpp
  src/expiring_slam_toolbox_main.cpp
)
target_include_directories(expiring_slam_toolbox PRIVATE include)
target_compile_features(expiring_slam_toolbox PUBLIC cxx_std_17)
ament_target_dependencies(expiring_slam_toolbox ${slam_adapter_dependencies})
# karto 头引入 boost::serialization，slam_toolbox 导出库不带该传递依赖；
# sync/toolbox_common/kartoSlamToolbox 在导出清单里是裸库名（无 imported target），
# 显式链接（rpath 已含 /opt/ros/humble/lib）。
target_link_libraries(expiring_slam_toolbox
  ${Boost_SERIALIZATION_LIBRARY}
  ${SYNC_SLAM_TOOLBOX_LIB}
  ${TOOLBOX_COMMON_LIB}
  ${KARTO_SLAM_TOOLBOX_LIB})

install(TARGETS
  ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS pose_adapter_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS expiring_slam_toolbox
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch config maps pcd
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(localization_contract test/localization_contract_test.cpp)
  target_link_libraries(localization_contract ${PROJECT_NAME}_core)
  ament_target_dependencies(localization_contract ${dependencies})

  ament_add_gtest(pose_adapter_test test/pose_adapter_test.cpp)
  target_link_libraries(pose_adapter_test ${PROJECT_NAME}_core)
  ament_target_dependencies(pose_adapter_test nav_msgs tf2)

  ament_add_gtest(divergence_detector_test test/divergence_detector_test.cpp)
  target_link_libraries(divergence_detector_test ${PROJECT_NAME}_core)
  ament_target_dependencies(divergence_detector_test ${dependencies})

  # 节点级：驱动真实 PoseAdapterNode 验证发散门控的运行时行为。
  # pose_adapter_node.cpp 目前只编进可执行文件（没有单独的 _nodes 库），
  # 所以这里把源文件直接加进 target，避免为一个测试引入新的库层。
  ament_add_gtest(pose_adapter_divergence_node_test
    test/pose_adapter_divergence_node_test.cpp
    src/pose_adapter_node.cpp
  )
  target_link_libraries(pose_adapter_divergence_node_test ${PROJECT_NAME}_core)
  ament_target_dependencies(pose_adapter_divergence_node_test ${dependencies})

  ament_add_pytest_test(localization_launch test/localization_launch_test.py)

  # A 批：SLAM 适配器最终采纳检查的运行时验收。
  ament_add_pytest_test(expiring_slam_adoption test/test_expiring_slam_adoption.py TIMEOUT 240)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_dependencies(${dependencies})
ament_package()
