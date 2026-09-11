cmake_minimum_required(VERSION 3.8)
project(sentry_frame_adapter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

set(dependencies
  example_interfaces
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  sentry_interfaces
  std_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
)

add_library(${PROJECT_NAME}_core
  src/safety_gate.cpp
  src/twist_transform.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}_core geometry_msgs)

add_library(${PROJECT_NAME}_nodes
  src/cmd_spin_bridge_node.cpp
  src/cmd_vel_adapter_node.cpp
  src/frame_publisher_node.cpp
  src/safety_gate_node.cpp
  src/twist_transformer_node.cpp
)
target_include_directories(${PROJECT_NAME}_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_nodes PUBLIC cxx_std_17)
target_link_libraries(${PROJECT_NAME}_nodes ${PROJECT_NAME}_core)
ament_target_dependencies(${PROJECT_NAME}_nodes ${dependencies})

add_executable(frame_publisher_node src/frame_publisher_main.cpp)
target_link_libraries(frame_publisher_node ${PROJECT_NAME}_nodes)
ament_target_dependencies(frame_publisher_node ${dependencies})

add_executable(twist_transformer_node src/twist_transformer_main.cpp)
target_link_libraries(twist_transformer_node ${PROJECT_NAME}_nodes)
ament_target_dependencies(twist_transformer_node ${dependencies})

add_executable(cmd_spin_bridge_node src/cmd_spin_bridge_main.cpp)
target_link_libraries(cmd_spin_bridge_node ${PROJECT_NAME}_nodes)
ament_target_dependencies(cmd_spin_bridge_node ${dependencies})

add_executable(cmd_vel_adapter_node src/cmd_vel_adapter_main.cpp)
target_link_libraries(cmd_vel_adapter_node ${PROJECT_NAME}_nodes)
ament_target_dependencies(cmd_vel_adapter_node ${dependencies})

add_executable(safety_gate_node src/safety_gate_main.cpp)
target_link_libraries(safety_gate_node ${PROJECT_NAME}_nodes)
ament_target_dependencies(safety_gate_node ${dependencies})

install(TARGETS
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_nodes
  cmd_spin_bridge_node
  cmd_vel_adapter_node
  frame_publisher_node
  safety_gate_node
  twist_transformer_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(twist_transform_angles test/twist_transform_angles_test.cpp)
  target_link_libraries(twist_transform_angles ${PROJECT_NAME}_core)
  ament_target_dependencies(twist_transform_angles geometry_msgs)

  ament_add_gtest(angular_z_cmd_spin_only test/angular_z_cmd_spin_only_test.cpp)
  target_link_libraries(angular_z_cmd_spin_only ${PROJECT_NAME}_core)
  ament_target_dependencies(angular_z_cmd_spin_only geometry_msgs)

  ament_add_gtest(cmd_vel_adapter test/cmd_vel_adapter_test.cpp)
  target_link_libraries(cmd_vel_adapter ${PROJECT_NAME}_core)
  ament_target_dependencies(cmd_vel_adapter geometry_msgs)

  ament_add_gtest(missing_joint_state_outputs_zero test/missing_joint_state_outputs_zero_test.cpp)
  target_link_libraries(missing_joint_state_outputs_zero ${PROJECT_NAME}_core)
  ament_target_dependencies(missing_joint_state_outputs_zero geometry_msgs)

  ament_add_gtest(controller_inactive_outputs_zero test/controller_inactive_outputs_zero_test.cpp)
  target_link_libraries(controller_inactive_outputs_zero ${PROJECT_NAME}_core)
  ament_target_dependencies(controller_inactive_outputs_zero geometry_msgs)

  ament_add_gtest(cmd_spin_bridge test/cmd_spin_bridge_test.cpp)
  target_link_libraries(cmd_spin_bridge ${PROJECT_NAME}_core)
  ament_target_dependencies(cmd_spin_bridge geometry_msgs)

  ament_add_gtest(safety_gate test/safety_gate_test.cpp)
  target_link_libraries(safety_gate ${PROJECT_NAME}_core)
  ament_target_dependencies(safety_gate geometry_msgs)

  # 节点级集成测试：用假 TF broadcaster 驱动真实节点，覆盖纯函数测不到的
  # lookupTransform 方向、四元数->yaw 提取、TF 新鲜度交互。不需要 Gazebo。
  ament_add_gtest(cmd_vel_adapter_node_tf test/cmd_vel_adapter_node_tf_test.cpp)
  target_link_libraries(cmd_vel_adapter_node_tf ${PROJECT_NAME}_nodes)
  ament_target_dependencies(cmd_vel_adapter_node_tf ${dependencies})

  ament_add_gtest(safety_gate_node_readiness test/safety_gate_node_readiness_test.cpp)
  target_link_libraries(safety_gate_node_readiness ${PROJECT_NAME}_nodes)
  ament_target_dependencies(safety_gate_node_readiness ${dependencies})
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core ${PROJECT_NAME}_nodes)
ament_export_dependencies(${dependencies})
ament_package()
