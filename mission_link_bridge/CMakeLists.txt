cmake_minimum_required(VERSION 3.16)
project(mission_link_bridge VERSION 1.0.0 LANGUAGES CXX)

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
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

set(WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor -Wcast-align
  -Woverloaded-virtual -Wformat=2)
if(MISSION_LINK_WERROR)
  list(APPEND WARNINGS -Werror)
endif()

# --- Conversion + adapter library (no node; unit-testable) -----------------
add_library(${PROJECT_NAME}_adapters SHARED
  src/bridge_config.cpp
  src/conversions.cpp
  src/image_converter.cpp
  src/point_cloud_converter.cpp
  src/topic_adapter.cpp)
target_include_directories(${PROJECT_NAME}_adapters PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_include_directories(${PROJECT_NAME}_adapters SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_adapters PUBLIC
  mission_link_core::mission_link_core
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  ${std_msgs_TARGETS}
  ${builtin_interfaces_TARGETS}
  ${rcl_interfaces_TARGETS}
  PRIVATE opencv_core opencv_imgproc opencv_imgcodecs)
target_compile_options(${PROJECT_NAME}_adapters PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:${WARNINGS}>)

# --- Bridge node (component + standalone multi-threaded executable) ---------
add_library(sensor_bridge_component SHARED src/sensor_bridge_node.cpp)
target_link_libraries(sensor_bridge_component PUBLIC
  ${PROJECT_NAME}_adapters
  rclcpp_components::component
  diagnostic_updater::diagnostic_updater
  ${diagnostic_msgs_TARGETS})
target_compile_options(sensor_bridge_component PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:${WARNINGS}>)
rclcpp_components_register_nodes(sensor_bridge_component
  "mission_link::bridge::SensorBridgeNode")

add_executable(sensor_bridge_node src/sensor_bridge_main.cpp)
target_link_libraries(sensor_bridge_node sensor_bridge_component)
target_compile_options(sensor_bridge_node PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:${WARNINGS}>)

# --- HK sensor simulator (test / demo tool) ---------------------------------
add_library(hk_sensor_simulator_component SHARED src/hk_sensor_simulator.cpp)
target_include_directories(hk_sensor_simulator_component SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(hk_sensor_simulator_component PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${nav_msgs_TARGETS}
  PRIVATE opencv_core opencv_imgproc)
target_compile_options(hk_sensor_simulator_component PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:${WARNINGS}>)
rclcpp_components_register_node(hk_sensor_simulator_component
  PLUGIN "mission_link::bridge::HkSensorSimulator"
  EXECUTABLE hk_sensor_simulator)

# --- Install -----------------------------------------------------------------
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}_adapters sensor_bridge_component hk_sensor_simulator_component
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS sensor_bridge_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(mission_link_core rclcpp rclcpp_components sensor_msgs nav_msgs
  std_msgs builtin_interfaces rcl_interfaces diagnostic_updater diagnostic_msgs)

# --- Tests -------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name
      test_conversions
      test_point_cloud_converter
      test_image_converter
      test_rate_limiter
      test_bridge_config)
    ament_add_gtest(${test_name} test/${test_name}.cpp TIMEOUT 120)
    target_link_libraries(${test_name} ${PROJECT_NAME}_adapters opencv_core opencv_imgcodecs)
    target_include_directories(${test_name} SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
  endforeach()

  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_bridge_integration.launch.py TIMEOUT 120)
endif()

ament_package()
