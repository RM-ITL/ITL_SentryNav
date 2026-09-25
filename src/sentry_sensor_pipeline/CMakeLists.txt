cmake_minimum_required(VERSION 3.8)
project(sentry_sensor_pipeline)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

set(dependencies
  rclcpp
  sensor_msgs
  sentry_interfaces
  std_msgs
  livox_ros_driver2
)

add_library(${PROJECT_NAME}_core
  src/mid360_message_contract.cpp
  src/mid360_mock_pipeline.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_core PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}_core ${dependencies})

add_library(${PROJECT_NAME}_node_lib
  src/mid360_pipeline_node.cpp
)
target_include_directories(${PROJECT_NAME}_node_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_node_lib PUBLIC cxx_std_17)
ament_target_dependencies(${PROJECT_NAME}_node_lib ${dependencies})
target_link_libraries(${PROJECT_NAME}_node_lib ${PROJECT_NAME}_core)

add_executable(mid360_pipeline_node src/mid360_pipeline_main.cpp)
target_link_libraries(mid360_pipeline_node ${PROJECT_NAME}_node_lib ${PROJECT_NAME}_core)
ament_target_dependencies(mid360_pipeline_node ${dependencies})

install(TARGETS
  ${PROJECT_NAME}_core
  ${PROJECT_NAME}_node_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS mid360_pipeline_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/verify_real_sensor_bag.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_real_sensor_bag
)

install(PROGRAMS scripts/mapping_scan_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mapping_scan_gate
)

# A 批（task-2026-09-14-near-cloud-software.md §3 A2）：保留有效期的建图投影。
install(PROGRAMS scripts/mapping_projection.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME mapping_projection
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(mid360_mock_pipeline test/mid360_mock_pipeline_test.cpp)
  target_link_libraries(mid360_mock_pipeline ${PROJECT_NAME}_core)
  ament_target_dependencies(mid360_mock_pipeline ${dependencies})

  ament_add_gtest(mid360_input_contract test/mid360_input_contract_test.cpp)
  target_link_libraries(mid360_input_contract ${PROJECT_NAME}_core)
  ament_target_dependencies(mid360_input_contract ${dependencies})

  ament_add_pytest_test(mid360_input_runtime test/test_mid360_input_runtime.py TIMEOUT 120)

  ament_add_pytest_test(
    real_sensor_bag_verifier
    test/test_real_sensor_bag_verifier.py
  )
  ament_add_pytest_test(pipeline_launch_clock test/test_pipeline_launch_clock.py TIMEOUT 30)
  # A 批：过期投影与扫描门的运行时验收。
  ament_add_pytest_test(mapping_expiry_projection test/test_mapping_expiry_projection.py TIMEOUT 120)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_core)
ament_export_dependencies(${dependencies})
ament_package()
