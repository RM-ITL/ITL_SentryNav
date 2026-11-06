cmake_minimum_required(VERSION 3.8)
project(sentry_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_custom_target(check_point_lio_simulation ALL
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/compose_localization.py --check
  COMMENT "Checking Point-LIO simulation against common source and explicit differences"
)
add_custom_target(check_mapping_terrain ALL
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/config_contracts.py --mapping-check
  COMMENT "Checking mapping terrain against shared navigation terrain source"
)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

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

install(TARGETS
  ${PROJECT_NAME}_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS pose_adapter_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
include("${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/install_config.cmake")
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
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_dependencies(${dependencies})
ament_package()
