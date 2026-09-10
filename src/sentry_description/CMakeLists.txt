cmake_minimum_required(VERSION 3.8)
project(sentry_description)

find_package(ament_cmake REQUIRED)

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
