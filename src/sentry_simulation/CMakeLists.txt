cmake_minimum_required(VERSION 3.8)
project(sentry_simulation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  ${PROJECT_NAME}/sim_cloud_adapter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sim_cloud_adapter
)

# 运行时判据脚本：需要仿真+定位+terrain 链已在运行才有意义，不是 pytest 用例。
install(PROGRAMS
  test/verify_height_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_height_gate
)

# 闭环判据：发 goal 并断言车真的走到了、且避开障碍。verify_height_gate 只验静止
# 几何，这条覆盖运动维度（MPPI 输出、goal checker、TF 外推、避障是否真生效）。
install(PROGRAMS
  test/verify_nav_loop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_nav_loop
)

install(DIRECTORY
  config
  launch
  models
  test
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # 几何一致性：仿真 SDF 的雷达安装位姿必须与 sentry_description 的 URDF 同源，
  # 否则仿真里验出来的高度门结论迁移不到实车。
  ament_add_pytest_test(sim_geometry_matches_urdf test/test_sim_geometry_matches_urdf.py)
  ament_add_pytest_test(sim_launch_contract test/test_sim_launch_contract.py)
endif()

ament_package()
