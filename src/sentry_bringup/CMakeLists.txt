cmake_minimum_required(VERSION 3.8)
project(sentry_bringup)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(sentry_interfaces REQUIRED)
find_package(sentry_description REQUIRED)
find_package(sentry_frame_adapter REQUIRED)
find_package(sentry_localization REQUIRED)
find_package(sisyphus_nav REQUIRED)
find_package(sentry_bridge REQUIRED)
find_package(sentry_sensor_pipeline REQUIRED)

add_executable(tf_ownership_probe tools/tf_ownership_probe.cpp)
target_compile_features(tf_ownership_probe PRIVATE cxx_std_17)
target_link_libraries(tf_ownership_probe nlohmann_json::nlohmann_json)
ament_target_dependencies(tf_ownership_probe rclcpp tf2_msgs)
install(TARGETS tf_ownership_probe DESTINATION lib/${PROJECT_NAME})

install(FILES
  README.md
  LAUNCH_ARGS.md
  DESTINATION share/${PROJECT_NAME}
)

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/launch)
  install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
  )
endif()
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/check_runtime_readiness.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME check_runtime_readiness
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(competition_launch test/competition_launch_test.py)
  # 把 LAUNCH_ARGS.md 钉在 competition.launch.py 上，防止参数表随代码漂移。
  ament_add_pytest_test(launch_args_doc test/launch_args_doc_test.py)
  ament_add_pytest_test(nav_script test/nav_script_test.py)
  # 实车取证录制脚本契约：原始输入话题、磁盘门禁与 dry-run 不得退化。
  ament_add_pytest_test(real_evidence_script test/real_evidence_script_test.py)
  ament_add_pytest_test(real_evidence_failure test/real_evidence_failure_test.py TIMEOUT 60)
  ament_add_pytest_test(bag_contents test/bag_contents_test.py)
  ament_add_pytest_test(real_evidence_probe_runtime test/real_evidence_probe_runtime_test.py TIMEOUT 30)
  ament_add_pytest_test(field_entry test/field_entry_test.py TIMEOUT 45)
  ament_add_pytest_test(usability_cli test/usability_cli_test.py TIMEOUT 60)
  ament_add_pytest_test(usability_readiness test/usability_readiness_test.py TIMEOUT 30)
  ament_add_pytest_test(launch_smoke test/launch_smoke_test.py TIMEOUT 60)
  ament_add_pytest_test(delivery_integrity test/delivery_integrity_test.py TIMEOUT 45)
  ament_add_pytest_test(mapping_readiness_freshness test/mapping_readiness_freshness_test.py TIMEOUT 45)
  ament_add_pytest_test(map_content_validation test/map_content_validation_test.py)
  ament_add_pytest_test(map_edit_workflow test/map_edit_workflow_test.py TIMEOUT 90)
  ament_add_pytest_test(mapping_projection_runtime test/mapping_projection_runtime_test.py TIMEOUT 90)
  ament_add_pytest_test(mapping_pipeline_runtime test/mapping_pipeline_runtime_test.py TIMEOUT 120)
  ament_add_pytest_test(navigation_recovery_runtime test/navigation_recovery_runtime_test.py TIMEOUT 60)
  ament_add_pytest_test(planning_unknown_runtime test/planning_unknown_runtime_test.py TIMEOUT 60)
  ament_add_pytest_test(navigation_map_policy_runtime test/navigation_map_policy_runtime_test.py TIMEOUT 180)
  ament_add_pytest_test(costmap_expiry_runtime test/costmap_expiry_runtime_test.py TIMEOUT 60)
  ament_add_pytest_test(terrain_validity_chain_runtime test/terrain_validity_chain_runtime_test.py TIMEOUT 90)
  # B/D contract: the real loam obstacle-cloud callback must preserve all
  # provenance and integer-time bytes while applying only the landing transform.
  ament_add_pytest_test(obstacle_provenance_runtime test/obstacle_provenance_runtime_test.py TIMEOUT 30)
  ament_add_pytest_test(runtime_readiness test/runtime_readiness_test.py)
  ament_add_pytest_test(runtime_readiness_cli test/runtime_readiness_cli_test.py TIMEOUT 25)
  ament_add_pytest_test(runtime_readiness_status_runtime test/runtime_readiness_status_runtime_test.py TIMEOUT 100)
endif()

ament_package()
