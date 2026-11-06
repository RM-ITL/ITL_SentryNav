# Install registered root configuration at compatibility package share paths.
# Values remain in config/, never in this helper or a copied source directory.
find_package(Python3 REQUIRED COMPONENTS Interpreter)
get_filename_component(_sentry_workspace "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${_sentry_workspace}/config/resources.yaml")
execute_process(
  COMMAND "${Python3_EXECUTABLE}" "${_sentry_workspace}/scripts/config_assets.py" --package "${PROJECT_NAME}"
  RESULT_VARIABLE _sentry_config_result
  OUTPUT_VARIABLE _sentry_config_rows
  ERROR_VARIABLE _sentry_config_error
  OUTPUT_STRIP_TRAILING_WHITESPACE
)
if(NOT _sentry_config_result EQUAL 0)
  message(FATAL_ERROR "Root configuration install map failed: ${_sentry_config_error}")
endif()
string(REPLACE "\n" ";" _sentry_config_rows "${_sentry_config_rows}")
foreach(_sentry_row IN LISTS _sentry_config_rows)
  string(REPLACE "|" ";" _sentry_parts "${_sentry_row}")
  list(GET _sentry_parts 0 _sentry_source)
  list(GET _sentry_parts 1 _sentry_target)
  get_filename_component(_sentry_directory "${_sentry_target}" DIRECTORY)
  get_filename_component(_sentry_filename "${_sentry_target}" NAME)
  install(FILES "${_sentry_workspace}/${_sentry_source}"
    DESTINATION "share/${PROJECT_NAME}/${_sentry_directory}"
    RENAME "${_sentry_filename}")
endforeach()
