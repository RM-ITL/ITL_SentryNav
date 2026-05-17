cmake_minimum_required(VERSION 3.8)
project(sentry_bringup)

find_package(ament_cmake REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(sentry_description REQUIRED)
find_package(sentry_frame_adapter REQUIRED)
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

ament_package()
