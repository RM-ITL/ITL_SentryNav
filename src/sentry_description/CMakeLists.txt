cmake_minimum_required(VERSION 3.8)
project(sentry_description)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

add_custom_target(check_description_geometry ALL
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/compose_geometry.py --check
  COMMENT "Checking shared nominal geometry outputs"
)

include("${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/install_config.cmake")
install(DIRECTORY
  launch
  urdf
  resource
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # 几何断言：把整条外参链乘起来验证 loam_interface 的坐标前缀形状。
  ament_add_pytest_test(urdf_frame_geometry test/test_urdf_frame_geometry.py)
endif()

ament_package()
