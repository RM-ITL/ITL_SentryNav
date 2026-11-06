cmake_minimum_required(VERSION 3.10)
project(sisyphus_nav)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Do not install stale generated profiles, even when tests are disabled.
add_custom_target(check_nav2_profiles ALL
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/scripts/compose_nav2_params.py --check --sidecar-dir ${CMAKE_CURRENT_BINARY_DIR}/plan_provenance --snapshot-dir ${CMAKE_CURRENT_BINARY_DIR}/factory_sources
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/params.py check
  WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  COMMENT "Checking Nav2 profile sources against runtime YAML"
)
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/plan_provenance/ DESTINATION share/${PROJECT_NAME}/config/provenance)
install(DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/factory_sources/ DESTINATION share/${PROJECT_NAME}/factory_sources)
install(FILES scripts/compose_nav2_params.py DESTINATION share/${PROJECT_NAME}/tools)


add_executable(odom_bridge src/odom_bridge.cpp)
target_include_directories(odom_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(odom_bridge rclcpp nav_msgs geometry_msgs tf2_ros)
install(TARGETS odom_bridge DESTINATION lib/${PROJECT_NAME})

include("${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/install_config.cmake")
install(DIRECTORY
  config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
  scripts/verify_params.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(FILES
  docs/TUNING_GUIDE.md
  DESTINATION share/${PROJECT_NAME}/docs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(config_composition test/config_composition_test.py)
  ament_add_pytest_test(sisyphus_bringup_launch test/sisyphus_bringup_launch_test.py)
endif()

ament_package()
