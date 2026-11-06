cmake_minimum_required(VERSION 3.10)
project(sentry_odin_overlay)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/odin1_sensor_adapter.py
  scripts/odin1_tf_monitor.py
  DESTINATION lib/${PROJECT_NAME}
)

include("${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/install_config.cmake")
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(odin1_overlay_launch test/odin1_overlay_launch_test.py)
  ament_add_pytest_test(odin1_overlay_runtime test/odin1_overlay_runtime_test.py)
endif()

ament_package()
