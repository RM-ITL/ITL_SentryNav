cmake_minimum_required(VERSION 3.8)
project(sentry_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BridgeStatus.msg"
  "msg/SensorHealth.msg"
  "msg/NavGoalCmd.msg"
  "msg/SpeedDiagnostic.msg"
  "msg/ExpiringLaserScan.msg"
  "msg/TerrainCloudStatus.msg"
  "msg/TerrainConsumerStatus.msg"
  "msg/ObstacleCloudStatus.msg"
  "msg/TfContractStatus.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_include_directories(include/${PROJECT_NAME})

ament_package()
