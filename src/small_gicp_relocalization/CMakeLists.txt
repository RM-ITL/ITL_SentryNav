cmake_minimum_required(VERSION 3.11)
project(small_gicp_relocalization)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
# add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
ament_auto_find_build_dependencies()

# Add small_gicp dependency
include(FetchContent)
include(cmake/small_gicp_revision.cmake)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
# If the source was fetched before, reuse the local cache and skip any remote git update.
set(FETCHCONTENT_UPDATES_DISCONNECTED ON)
FetchContent_Declare(
  small_gicp
  GIT_REPOSITORY https://github.com/koide3/small_gicp.git
  # 固定当前已构建并验证的来源，避免干净构建随 master 更新而换算法实现。
  GIT_TAG "${ITL_SMALL_GICP_REVISION}"
)
function(verify_small_gicp_source source_dir)
  execute_process(
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_small_gicp.py"
      --path "${source_dir}"
    RESULT_VARIABLE small_gicp_check_result
    OUTPUT_VARIABLE small_gicp_check_output
    ERROR_VARIABLE small_gicp_check_error
  )
  if(NOT small_gicp_check_result EQUAL 0)
    message(FATAL_ERROR "${small_gicp_check_output}\n${small_gicp_check_error}")
  endif()
  message(STATUS "Verified small_gicp: ${small_gicp_check_output}")
endfunction()
# 本地覆盖先验证，再允许依赖的 CMake 运行；在线获取仍固定到同一提交。
if(FETCHCONTENT_SOURCE_DIR_SMALL_GICP)
  verify_small_gicp_source("${FETCHCONTENT_SOURCE_DIR_SMALL_GICP}")
endif()
FetchContent_MakeAvailable(small_gicp)
if(NOT FETCHCONTENT_SOURCE_DIR_SMALL_GICP)
  verify_small_gicp_source("${small_gicp_SOURCE_DIR}")
endif()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX small_gicp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(registration_runtime test/test_registration_runtime.py TIMEOUT 60)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  set(ament_cmake_clang_tidy_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-tidy")
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
