cmake_minimum_required(VERSION 3.10)
project(sentry_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(autoaim_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)

set(dependencies
  autoaim_msgs
  geometry_msgs
  rclcpp
  sensor_msgs
  sentry_interfaces
)

add_executable(sentry_bridge_node src/sentry_bridge_node.cpp)
target_compile_features(sentry_bridge_node PUBLIC cxx_std_17)
ament_target_dependencies(sentry_bridge_node ${dependencies})

install(TARGETS
  sentry_bridge_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

ament_package()
