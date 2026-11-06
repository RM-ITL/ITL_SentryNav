cmake_minimum_required(VERSION 3.10)
project(sentry_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(autoaim_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(Threads REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

set(dependencies
  autoaim_msgs
  geometry_msgs
  rclcpp
  rcl_interfaces
  sensor_msgs
  sentry_interfaces
  std_msgs
  std_srvs
)

# 协议编解码 + 解析状态机 + 串口 I/O。与 ROS 无关，便于 gtest 直接测。
add_library(${PROJECT_NAME}_protocol src/serial_port.cpp)
target_include_directories(${PROJECT_NAME}_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(${PROJECT_NAME}_protocol PUBLIC cxx_std_17)

add_executable(sentry_bridge_node src/sentry_bridge_node.cpp)
target_compile_features(sentry_bridge_node PUBLIC cxx_std_17)
target_link_libraries(sentry_bridge_node ${PROJECT_NAME}_protocol Threads::Threads)
ament_target_dependencies(sentry_bridge_node ${dependencies})

install(TARGETS ${PROJECT_NAME}_protocol
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS sentry_bridge_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

install(FILES README.md PROTOCOL.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)
# 假下位机模拟器：pty 回环判据的对端，也可用于把仿真链升级成字节级同构
install(PROGRAMS test/fake_lower_computer.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  # 线上长度与协议文档 §5/§6 表格的锁定，以及编解码往返
  ament_add_gtest(codec test/codec_test.cpp)
  target_link_libraries(codec ${PROJECT_NAME}_protocol)

  # 协议 §4.3 七步重同步规则的逐条负例
  ament_add_gtest(frame_parser test/frame_parser_test.cpp)
  target_link_libraries(frame_parser ${PROJECT_NAME}_protocol)

  # 对端丢帧差分与计数器复位检测、许可位 fail-closed、坐标反变换互逆性
  ament_add_gtest(bridge_core test/bridge_core_test.cpp)
  target_link_libraries(bridge_core ${PROJECT_NAME}_protocol)

  # 写路径：合并、时间预算、stall 与硬错的区分。在真 pty 上跑真内核 EAGAIN/poll。
  ament_add_gtest(serial_port test/serial_port_test.cpp)
  target_link_libraries(serial_port ${PROJECT_NAME}_protocol)

  # 包内交付协议必须存在；仅本地架构文档检查允许 skip。
  ament_add_pytest_test(protocol_doc_drift test/protocol_doc_drift_test.py TIMEOUT 60)

  # 独立 DDS 域与真 PTY：v3 当前超时、历史、人工恢复、重连和旧帧拒绝。
  ament_add_pytest_test(link_status test/link_status_test.py TIMEOUT 120)

  # Deterministic publish/log blocking on a real PTY; the shim is never installed.
  find_package(rmw REQUIRED)
  add_library(bridge_test_publish_blocker SHARED test/publish_blocker.cpp)
  target_compile_features(bridge_test_publish_blocker PRIVATE cxx_std_17)
  ament_target_dependencies(bridge_test_publish_blocker rmw)
  target_link_libraries(bridge_test_publish_blocker ${CMAKE_DL_LIBS} Threads::Threads)
  ament_add_pytest_test(publish_isolation test/publish_isolation_test.py TIMEOUT 120
    ENV "SENTRY_BRIDGE_PUBLISH_BLOCKER=$<TARGET_FILE:bridge_test_publish_blocker>"
        "SENTRY_BRIDGE_TEST_EXECUTABLE=$<TARGET_FILE:sentry_bridge_node>")

  # socat 伪 pty 回环：真串口路径的端到端判据。
  # 需要 socat 与已安装的 sentry_bridge_node；缺 socat 时用例自行 skip。
  ament_add_pytest_test(serial_loopback test/serial_loopback_test.py TIMEOUT 240)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_protocol)
ament_export_dependencies(${dependencies})

ament_package()
