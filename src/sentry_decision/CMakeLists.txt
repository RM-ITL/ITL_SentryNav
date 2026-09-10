cmake_minimum_required(VERSION 3.8)
project(sentry_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(example_interfaces REQUIRED)
find_package(autoaim_msgs REQUIRED)
find_package(tf2 REQUIRED)

set(DEPS
  rclcpp rclcpp_action rclcpp_components
  std_msgs geometry_msgs nav2_msgs example_interfaces autoaim_msgs tf2
)

add_library(${PROJECT_NAME} SHARED src/sentry_state_machine.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} ${DEPS})

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "sentry_decision::SentryStateMachine"
  EXECUTABLE sentry_decision_node
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
