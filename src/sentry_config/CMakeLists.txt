cmake_minimum_required(VERSION 3.10)
project(sentry_config)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# Whole-workspace configuration is canonical; never install stale generated validation settings.
set(WORKSPACE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${WORKSPACE_ROOT}/scripts/params.py" check
  RESULT_VARIABLE config_result OUTPUT_VARIABLE config_output ERROR_VARIABLE config_error)
if(NOT config_result EQUAL 0)
  message(FATAL_ERROR "Project tuning contracts failed: ${config_output}\n${config_error}")
endif()
# YAML changes do not force CMake to configure again. Check every incremental build
# before installing a profile that may no longer match the generated Nav2 overlay.
add_custom_target(check_project_tuning ALL
  COMMAND "${Python3_EXECUTABLE}" "${WORKSPACE_ROOT}/scripts/params.py" check
  COMMENT "Checking project tuning profiles and generated validation YAML"
)
ament_python_install_package(${PROJECT_NAME})
ament_get_python_install_dir(PYTHON_INSTALL_DIR)
install(FILES sentry_config/native_parameter_catalog.json DESTINATION "${PYTHON_INSTALL_DIR}/sentry_config")
add_custom_target(check_native_catalog ALL
  COMMAND "${Python3_EXECUTABLE}" "${WORKSPACE_ROOT}/scripts/generate_native_catalog.py"
  COMMENT "Checking native declaration type catalog")
install(DIRECTORY "${WORKSPACE_ROOT}/config/" DESTINATION share/${PROJECT_NAME}/config)
# Only manifest-declared tuning files are active. Unreferenced legacy files are
# not read; new modular profile files are active, not legacy remnants.
install(FILES README.md DESTINATION share/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(nav2_mppi_controller REQUIRED)
  find_package(rclcpp REQUIRED)
  add_executable(mppi_optimizer_oracle test/mppi_optimizer_oracle.cpp)
  target_compile_features(mppi_optimizer_oracle PRIVATE cxx_std_17)
  ament_target_dependencies(mppi_optimizer_oracle nav2_mppi_controller rclcpp)
  ament_add_pytest_test(mppi_optimizer_contract test/test_mppi_optimizer_contract.py TIMEOUT 30
    ENV "SENTRY_MPPI_ORACLE=$<TARGET_FILE:mppi_optimizer_oracle>")
  ament_add_pytest_test(plan_compare test/test_compare.py TIMEOUT 60)
  ament_add_pytest_test(run_plan test/test_run_plan.py TIMEOUT 60)
  ament_add_pytest_test(ros_yaml_conformance test/test_ros_yaml_conformance.py TIMEOUT 60)
  ament_add_pytest_test(config_system test/test_config_system.py TIMEOUT 60)
  ament_add_pytest_test(tuning_usability test/test_tuning_usability.py TIMEOUT 90)
  ament_add_pytest_test(explicit_data test/test_explicit_data.py TIMEOUT 60)
  ament_add_pytest_test(nav2gen test/test_nav2gen.py TIMEOUT 60)
  ament_add_pytest_test(native_registry test/test_native_registry.py TIMEOUT 60)
  ament_add_pytest_test(mppi_contract test/test_mppi_contract.py TIMEOUT 90)
  ament_add_pytest_test(native_localization test/test_native_localization.py TIMEOUT 60)
  ament_add_pytest_test(native_consumers test/test_native_consumers.py TIMEOUT 60)
  ament_add_pytest_test(pipeline_layout test/test_pipeline_layout.py TIMEOUT 90)
  ament_add_pytest_test(launch_bindings test/test_launch_bindings.py TIMEOUT 60)
endif()
ament_package()
