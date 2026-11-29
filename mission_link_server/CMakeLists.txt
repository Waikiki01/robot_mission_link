cmake_minimum_required(VERSION 3.16)
project(mission_link_server VERSION 1.0.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

option(MISSION_LINK_WERROR "Treat compiler warnings as errors" OFF)

find_package(ament_cmake REQUIRED)
find_package(mission_link_core REQUIRED)

set(WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wcast-align
  -Woverloaded-virtual -Wnull-dereference -Wdouble-promotion -Wformat=2)
if(MISSION_LINK_WERROR)
  list(APPEND WARNINGS -Werror)
endif()

# Server logic as a library so it can be embedded and tested in-process.
add_library(${PROJECT_NAME} SHARED
  src/console_reporter.cpp
  src/mission_server.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(${PROJECT_NAME} PUBLIC mission_link_core::mission_link_core)
target_compile_options(${PROJECT_NAME} PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:${WARNINGS}>)

add_executable(mission_planner_server src/main.cpp)
target_link_libraries(mission_planner_server ${PROJECT_NAME})
target_compile_options(mission_planner_server PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:${WARNINGS}>)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
# lib/<pkg> makes it discoverable by `ros2 run` and launch files; bin/ for
# plain shell use outside ROS.
install(TARGETS mission_planner_server
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS mission_planner_server
  RUNTIME DESTINATION bin)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mission_link_core)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_end_to_end test/test_end_to_end.cpp TIMEOUT 180)
  target_link_libraries(test_end_to_end ${PROJECT_NAME})
endif()

ament_package()
