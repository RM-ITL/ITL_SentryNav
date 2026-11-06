cmake_minimum_required(VERSION 3.10)
project(sentry_simulation)

# 本机 colcon 可能通过 Python 环境调用 CMake 4，而 Ubuntu 22.04 的
# jsoncppConfig.cmake 仍声明旧策略版本。Ignition Gazebo 的依赖链会加载它；
# 局部给出兼容下限，避免要求用户退回系统 CMake。
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
add_custom_target(check_simulation_geometry ALL
  COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/compose_geometry.py --check
  COMMENT "Checking generated SDF geometry and shared model"
)
find_package(ignition-gazebo6 REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# 发布 IMU link 的后求解位姿与速度，供独立比力一致性判据使用。
add_library(sentry_simulation_link_kinematics SHARED
  plugins/link_kinematics_publisher.cpp
)
target_link_libraries(sentry_simulation_link_kinematics
  ignition-gazebo6::ignition-gazebo6
)
install(TARGETS sentry_simulation_link_kinematics
  LIBRARY DESTINATION lib
)

# 可选力控 profile：与 VelocityControl 同一 topic / 局部速度语义，只改变执行方式。
add_library(sentry_simulation_planar_force_control SHARED
  plugins/planar_force_control.cpp
)
target_link_libraries(sentry_simulation_planar_force_control
  ignition-gazebo6::ignition-gazebo6
)
install(TARGETS sentry_simulation_planar_force_control
  LIBRARY DESTINATION lib
)

install(PROGRAMS
  ${PROJECT_NAME}/sim_cloud_adapter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sim_cloud_adapter
)

# 速度链第二级旋转（模拟电控）：big_yaw_link 系 -> chassis 系。
# 让 cmd_vel_adapter 的第一级旋转可以被端到端检验。
install(PROGRAMS
  ${PROJECT_NAME}/sim_chassis_executor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sim_chassis_executor
)

# Reuse the independent protocol fixture; never copy production bridge parsing logic.
install(FILES ../sentry_bridge/test/fake_lower_computer.py DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS ${PROJECT_NAME}/sim_production_fixture.py
  DESTINATION lib/${PROJECT_NAME} RENAME sim_production_fixture)

# 运行时判据脚本：需要仿真+定位+terrain 链已在运行才有意义，不是 pytest 用例。
install(PROGRAMS
  test/verify_height_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_height_gate
)

# 几何真值判据：verify_height_gate 只验 z 方向的标量，整体旋转仍可能让它通过。
# 这条断言 terrain 点云的姿态（地面法向）与位置（障碍落在 SDF footprint 内）。
install(PROGRAMS
  test/verify_terrain_geometry.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_terrain_geometry
)

# 闭环判据：发 goal 并断言车真的走到了、且避开障碍。verify_height_gate 只验静止
# 几何，这条覆盖运动维度（MPPI 输出、goal checker、TF 外推、避障是否真生效）。
install(PROGRAMS
  test/verify_nav_loop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_nav_loop
)

# 运动链诊断：绕过 Nav2，分别对照执行器输出、Gazebo 真值、LIO odom 与 TF。
install(PROGRAMS
  test/verify_motion_chain.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_motion_chain
)

# 隔离故障注入：独占 /clock，验证真实节点的断流、超时、回拨和恢复语义。
install(PROGRAMS
  test/verify_fault_injection.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_fault_injection
)

# 全仿真非零云台判据：真实关节 + Point-LIO TF + 两级速度旋转 + 物理停车。
install(PROGRAMS
  test/verify_gimbal_decoupling.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_gimbal_decoupling
)

# 旧双启动判据：分别验证健康放行与启动即缺源时不运动。
install(PROGRAMS
  test/verify_safety_gate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_safety_gate
)

# 同一会话的运动→故障→实际停止→恢复；输出完整时序、零速延迟与仿真停止路程。
install(PROGRAMS
  test/verify_safety_gate_transition.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_safety_gate_transition
)

# 绕障判据：目标正后方挡着障碍，断言车绕过去而不是撞上去。
# verify_nav_loop 走无障碍直线，它的 clearance 判据在那条路线上不可能失败。
install(PROGRAMS
  test/verify_obstacle_avoidance.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_obstacle_avoidance
)

# 长时程判据：其余判据单次运动最长几十秒，抓不到零偏等累积型漂移。
# 它是通用回归保护，不证明某个 satu_acc 配置是某次发散的唯一成因。
install(PROGRAMS
  test/verify_long_run_drift.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_long_run_drift
)

# 小陀螺判据：底盘持续自旋 + 导航同时进行。verify_nav_loop 的底盘不转向、
# verify_gimbal_decoupling 只在不导航时转云台；本判据补第一个复合工况，
# 验证连续增长 θ 下的两级旋转恒等式与 Point-LIO 旋转跟踪。
install(PROGRAMS
  test/verify_spin_nav.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_spin_nav
)

# 时间语义判据：gpu_lidar 是快照，伪逐点 time 只能选择 Point-LIO 的正确解析路径，
# 不能再把输出 odom 人为推到一帧之后。
install(PROGRAMS
  test/verify_timestamp_alignment.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_timestamp_alignment
)

# IMU 物理一致性：用 mid360_imu link 后求解运动反算比力，独立于 Point-LIO。
install(PROGRAMS
  test/verify_imu_consistency.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME verify_imu_consistency
)

include("${CMAKE_CURRENT_SOURCE_DIR}/../../scripts/install_config.cmake")
install(DIRECTORY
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
  ament_add_pytest_test(tuning_launch test/test_tuning_launch.py TIMEOUT 60)
  ament_add_pytest_test(sim_chassis_executor test/test_sim_chassis_executor.py)
  ament_add_pytest_test(terrain_geometry_math test/test_terrain_geometry_math.py)
  ament_add_pytest_test(nav_loop_geometry test/test_nav_loop_geometry.py)
  ament_add_pytest_test(footprint_clearance test/test_footprint_clearance.py)
  ament_add_pytest_test(ground_truth_guard test/test_ground_truth_guard.py)
  ament_add_pytest_test(imu_consistency_math test/test_imu_consistency_math.py)
  ament_add_pytest_test(timestamp_alignment_math test/test_timestamp_alignment.py)
  ament_add_pytest_test(production_sim test/test_production_sim.py)
  ament_add_pytest_test(sim_bridge_identity test/test_sim_bridge_identity.py TIMEOUT 90)
  ament_add_pytest_test(sim_bridge_cleanup test/test_sim_bridge_cleanup.py TIMEOUT 90)
  ament_add_pytest_test(verifier_regressions test/test_verifier_regressions.py)
  ament_add_pytest_test(gate_window test/test_gate_window.py)
  ament_add_pytest_test(recording_script_contract test/test_recording_script_contract.py)
  ament_add_pytest_test(safety_gate_transition test/test_safety_gate_transition.py)
endif()

ament_package()
