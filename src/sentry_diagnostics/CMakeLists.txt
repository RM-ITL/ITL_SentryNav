cmake_minimum_required(VERSION 3.8)
project(sentry_diagnostics)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_library(${PROJECT_NAME}_contract
  src/diagnostic_contract.cpp
)
target_include_directories(${PROJECT_NAME}_contract PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_features(${PROJECT_NAME}_contract PUBLIC cxx_std_17)

install(TARGETS
  ${PROJECT_NAME}_contract
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(diagnostic_contract test/diagnostic_contract_test.cpp)
  target_link_libraries(diagnostic_contract ${PROJECT_NAME}_contract)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_contract)
ament_package()
