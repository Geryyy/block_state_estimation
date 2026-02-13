cmake_minimum_required(VERSION 3.16)

project(block_state_estimation
  VERSION 0.1.0
  LANGUAGES CXX
)

# ============================================================
# Global settings
# ============================================================
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

# Default build type
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

# ============================================================
# Dependencies
# ============================================================

find_package(Eigen3 REQUIRED)
find_package(GTSAM REQUIRED)

# ============================================================
# Library
# ============================================================

add_library(block_state_estimation)

target_sources(block_state_estimation
  PRIVATE
    src/common/dummy.cpp            # optional, see note below
    src/kalman/dummy.cpp
    src/factor_graph/dummy.cpp
)

target_include_directories(block_state_estimation
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(block_state_estimation
  PUBLIC
    Eigen3::Eigen
    gtsam
)

target_compile_features(block_state_estimation
  PUBLIC cxx_std_17
)

# ============================================================
# Warnings (nice but not aggressive)
# ============================================================

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(block_state_estimation PRIVATE
    -Wall
    -Wextra
    -Wpedantic
  )
endif()

# ============================================================
# Examples
# ============================================================

add_executable(scene_tracking
  examples/scene_tracking.cpp
)

target_link_libraries(scene_tracking
  PRIVATE block_state_estimation
)

add_executable(manipulation_tracking
  examples/manipulation_tracking.cpp
)

target_link_libraries(manipulation_tracking
  PRIVATE block_state_estimation
)

# ============================================================
# Tests
# ============================================================

enable_testing()

add_executable(test_kalman
  tests/test_kalman.cpp
)

target_link_libraries(test_kalman
  PRIVATE block_state_estimation
)

add_test(NAME test_kalman COMMAND test_kalman)

add_executable(test_factor_graph
  tests/test_factor_graph.cpp
)

target_link_libraries(test_factor_graph
  PRIVATE block_state_estimation
)

add_test(NAME test_factor_graph COMMAND test_factor_graph)

# ============================================================
# Install (optional but clean)
# ============================================================

install(
  TARGETS block_state_estimation
  EXPORT block_state_estimationTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  EXPORT block_state_estimationTargets
  FILE block_state_estimationTargets.cmake
  NAMESPACE block_estimation::
  DESTINATION lib/cmake/block_state_estimation
)
