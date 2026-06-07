cmake_minimum_required(VERSION 3.8)
project(sentry_bringup)

find_package(ament_cmake REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(sentry_description REQUIRED)
find_package(sentry_frame_adapter REQUIRED)
find_package(sentry_localization REQUIRED)
find_package(sisyphus_nav REQUIRED)
find_package(sentry_bridge REQUIRED)
find_package(sentry_sensor_pipeline REQUIRED)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/launch)
  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
  )
endif()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(competition_launch test/competition_launch_test.py)
endif()

ament_package()
