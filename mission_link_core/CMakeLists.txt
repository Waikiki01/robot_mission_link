cmake_minimum_required(VERSION 3.16)
project(mission_link_core VERSION 1.0.0 LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

option(MISSION_LINK_WERROR "Treat compiler warnings as errors" OFF)
option(MISSION_LINK_SANITIZE "Build with AddressSanitizer + UBSan" OFF)

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)
find_package(Protobuf REQUIRED)

# ---------------------------------------------------------------------------
# Protobuf code generation
#
# protoc runs on the *build* host. When cross-compiling, point
# Protobuf_PROTOC_EXECUTABLE at a host protoc of the same version.
# ---------------------------------------------------------------------------
set(PROTO_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/proto)
set(PROTO_FILE ${PROTO_ROOT}/mission_link/v1/mission_link.proto)
set(GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated)
set(PROTO_SRC ${GEN_DIR}/mission_link/v1/mission_link.pb.cc)
set(PROTO_HDR ${GEN_DIR}/mission_link/v1/mission_link.pb.h)

file(MAKE_DIRECTORY ${GEN_DIR})
add_custom_command(
  OUTPUT ${PROTO_SRC} ${PROTO_HDR}
  COMMAND ${Protobuf_PROTOC_EXECUTABLE}
    --proto_path=${PROTO_ROOT}
    --cpp_out=${GEN_DIR}
    ${PROTO_FILE}
  DEPENDS ${PROTO_FILE}
  COMMENT "Generating C++ code from mission_link.proto"
  VERBATIM)

configure_file(
  include/mission_link_core/version.hpp.in
  ${GEN_DIR}/mission_link_core/version.hpp
  @ONLY)

# ---------------------------------------------------------------------------
# Library
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME} SHARED
  ${PROTO_SRC}
  src/client/link_client.cpp
  src/protocol/codec.cpp
  src/protocol/crc32.cpp
  src/protocol/frame.cpp
  src/transport/socket_utils.cpp
  src/transport/tcp_transport.cpp
  src/util/logging.cpp
)
add_library(${PROJECT_NAME}::${PROJECT_NAME} ALIAS ${PROJECT_NAME})

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
# Generated headers are third-party style code: SYSTEM silences warnings
# in consumers that compile with -Werror.
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC
  $<BUILD_INTERFACE:${GEN_DIR}>)
target_link_libraries(${PROJECT_NAME} PUBLIC protobuf::libprotobuf Threads::Threads)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
set_target_properties(${PROJECT_NAME} PROPERTIES
  VERSION ${PROJECT_VERSION}
  SOVERSION ${PROJECT_VERSION_MAJOR}
  POSITION_INDEPENDENT_CODE ON)

set(MISSION_LINK_WARNINGS -Wall -Wextra -Wpedantic -Wshadow -Wnon-virtual-dtor
  -Wcast-align -Wunused -Woverloaded-virtual -Wnull-dereference -Wdouble-promotion -Wformat=2)
if(MISSION_LINK_WERROR)
  list(APPEND MISSION_LINK_WARNINGS -Werror)
endif()
# Strict warnings for our sources only; never for generated protobuf code.
set_source_files_properties(${PROTO_SRC} PROPERTIES COMPILE_OPTIONS "-w")
target_compile_options(${PROJECT_NAME} PRIVATE
  $<$<CXX_COMPILER_ID:GNU,Clang>:${MISSION_LINK_WARNINGS}>)

if(MISSION_LINK_SANITIZE)
  target_compile_options(${PROJECT_NAME} PUBLIC -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(${PROJECT_NAME} PUBLIC -fsanitize=address,undefined)
endif()

# ---------------------------------------------------------------------------
# Install / export
# ---------------------------------------------------------------------------
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY ${GEN_DIR}/ DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp")
install(DIRECTORY proto/ DESTINATION share/${PROJECT_NAME}/proto)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(Protobuf Threads)

# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Generated/configured sources live in the build tree and are not linted.
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name test_crc32 test_frame test_backoff test_link_client)
    ament_add_gtest(${test_name} test/${test_name}.cpp TIMEOUT 120)
    target_link_libraries(${test_name} ${PROJECT_NAME})
    target_compile_options(${test_name} PRIVATE
      $<$<CXX_COMPILER_ID:GNU,Clang>:${MISSION_LINK_WARNINGS}>)
  endforeach()
endif()

ament_package()
