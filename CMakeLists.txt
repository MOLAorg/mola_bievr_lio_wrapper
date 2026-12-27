# ------------------------------------------------------------------------------
#                       mola_bievr_lio_wrapper
#
# Copyright (C) 2026, Jose Luis Blanco-Claraco
# All rights reserved.
# Released under GNU GPL v3. See LICENSE file.
# See THIRD_PARTY_NOTICES.md for the licensing terms of the vendored
# BIEVR-LIO code under third_party/.
# ------------------------------------------------------------------------------

cmake_minimum_required(VERSION 3.22...3.31)  # Ubuntu 22.04+

if("$ENV{ROS_VERSION}" STREQUAL "2")
  set(DETECTED_ROS2 TRUE)
endif()

project(mola_bievr_lio_wrapper LANGUAGES CXX)

# MOLA CMake scripts: "mola_xxx()"
find_package(mola_common REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(TBB REQUIRED CONFIG)
find_package(Ceres REQUIRED)
find_package(mrpt_maps REQUIRED)
find_package(mrpt_obs REQUIRED)
find_package(CLI11 REQUIRED)
find_package(mola_kernel REQUIRED)
find_package(mola_yaml REQUIRED)

if(DETECTED_ROS2)
  find_package(ament_cmake REQUIRED)
  if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
  endif()
endif()

# -----------------------------------------------------------------------------
#  bievr_lio_core_vendored: upstream's ROS-free core (unmodified) plus
#  bievrlio::Driver, which feeds it as upstream's node does. No ROS or MOLA
#  dependency.
#
#  Upstream needs C++20; bievrlio/Driver.h is plain C++17 so that this
#  requirement stays private to this static library.
# -----------------------------------------------------------------------------
set(BIEVRLIO_UPSTREAM_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/bievr_lio)
set(BIEVRLIO_UPSTREAM_SOURCES
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/bievr_map.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/common.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/imu_integrator.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/inertial_factor.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/ls_optimizer.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/pipeline.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/preprocess.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/prior_factor.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/synchronizer.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/timing.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/undistort.cpp
  ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/src/utils.cpp
)
# Vendored code is built as upstream wrote it: its warnings are not ours. Its
# log goes to the driver by means of a header included before each source.
set_source_files_properties(${BIEVRLIO_UPSTREAM_SOURCES} PROPERTIES
  COMPILE_OPTIONS "-w;-include;${CMAKE_CURRENT_SOURCE_DIR}/core/src/UpstreamLog.h"
  OBJECT_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/core/src/UpstreamLog.h)
# The friend functions of UpstreamMap.h are not templates, on purpose.
set_source_files_properties(core/src/Driver.cpp PROPERTIES
  COMPILE_OPTIONS "-Wno-non-template-friend")

add_library(bievr_lio_core_vendored STATIC
  ${BIEVRLIO_UPSTREAM_SOURCES}
  core/src/Driver.cpp
)
target_include_directories(bievr_lio_core_vendored
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/core/include>
)
target_include_directories(bievr_lio_core_vendored SYSTEM
  PRIVATE
    ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/include
)
# Upstream's mode for its logger.
target_compile_definitions(bievr_lio_core_vendored PRIVATE MODE_LPP)
target_compile_features(bievr_lio_core_vendored PRIVATE cxx_std_20)
target_link_libraries(bievr_lio_core_vendored
  PUBLIC Eigen3::Eigen
  PRIVATE
    Ceres::ceres
    TBB::tbb
)
set_target_properties(bievr_lio_core_vendored PROPERTIES POSITION_INDEPENDENT_CODE ON)

# -----------------------------------------------------------------------------
#  mola_bievr_lio_wrapper: the mola-cli module
# -----------------------------------------------------------------------------
mola_add_library(
  TARGET ${PROJECT_NAME}
  SOURCES
    module/src/BievrLioOdometry.cpp
    module/src/BievrLioOdometry_Adapters.cpp
    # Last:
    module/src/register.cpp
  PUBLIC_LINK_LIBRARIES
    mrpt::mrpt_maps
    mrpt::mrpt_obs
    mola::mola_kernel
    mola::mola_yaml
  PRIVATE_LINK_LIBRARIES
    # Static and not exported: absorbed into this .so.
    bievr_lio_core_vendored
  CMAKE_DEPENDENCIES
    mola_kernel
    mrpt_maps
)

target_include_directories(${PROJECT_NAME}
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/module/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE
    module/src
)
install(
  DIRECTORY module/include/
  DESTINATION ${CMAKE_INSTALL_PREFIX}/include
)

install(
  DIRECTORY
    mola-cli-launchs
    pipelines
  DESTINATION
    share/${PROJECT_NAME}
)

# -----------------------------------------------------------------------------
#  Tests: the driver, on synthetic data, alone and against upstream's own loop,
#  the conversion of a scan, and the parameters of the module.
# -----------------------------------------------------------------------------
if(DETECTED_ROS2 AND BUILD_TESTING AND ament_cmake_gtest_FOUND)
  ament_add_gtest(test_bievrlio_driver core/test/test_driver.cpp)
  target_link_libraries(test_bievrlio_driver bievr_lio_core_vendored)

  # This one includes upstream's headers, to compare with it.
  ament_add_gtest(test_bievrlio_against_upstream core/test/test_against_upstream.cpp)
  target_include_directories(test_bievrlio_against_upstream SYSTEM
    PRIVATE ${BIEVRLIO_UPSTREAM_DIR}/BIEVR/include)
  target_compile_definitions(test_bievrlio_against_upstream PRIVATE MODE_LPP)
  target_compile_features(test_bievrlio_against_upstream PRIVATE cxx_std_20)
  target_link_libraries(test_bievrlio_against_upstream
    bievr_lio_core_vendored Ceres::ceres TBB::tbb)

  # The adapters are private to the module: their header is in its sources.
  ament_add_gtest(test_bievrlio_adapters module/test/test_adapters.cpp)
  target_include_directories(test_bievrlio_adapters PRIVATE module/src)
  target_link_libraries(test_bievrlio_adapters ${PROJECT_NAME} bievr_lio_core_vendored)

  ament_add_gtest(test_bievrlio_module module/test/test_module.cpp)
  target_link_libraries(test_bievrlio_module ${PROJECT_NAME} bievr_lio_core_vendored)
  target_compile_definitions(test_bievrlio_module
    PRIVATE
      PIPELINES_DIR="${CMAKE_CURRENT_SOURCE_DIR}/pipelines"
      UPSTREAM_PARAMS_YAML="${BIEVRLIO_UPSTREAM_DIR}/config/params.yaml")
endif()

# -----------------------------------------------------------------------------
#  mola-bievr-lio-cli: the offline, lossless CLI app
# -----------------------------------------------------------------------------
find_package(mola_input_rawlog) # optional
find_package(mola_input_rosbag2) # optional
find_package(mola_input_rosbag1) # optional
find_package(mola_input_kitti_dataset) # optional

mola_add_executable(
  TARGET  mola-bievr-lio-cli
  SOURCES apps/mola-bievr-lio-cli.cpp
  LINK_LIBRARIES
    ${PROJECT_NAME}
    mrpt::mrpt_maps
    CLI11::CLI11
)

foreach(input rawlog rosbag2 rosbag1 kitti_dataset)
  if(mola_input_${input}_FOUND)
    string(TOUPPER ${input} INPUT_UPPER)
    string(REPLACE "_DATASET" "" INPUT_UPPER ${INPUT_UPPER})
    message(STATUS "mola-bievr-lio-cli: with mola_input_${input}")
    target_link_libraries(mola-bievr-lio-cli mola::mola_input_${input})
    target_compile_definitions(mola-bievr-lio-cli PRIVATE HAVE_MOLA_INPUT_${INPUT_UPPER})
  else()
    message(STATUS "mola-bievr-lio-cli: without mola_input_${input}")
  endif()
endforeach()

# -----------------------------------------------------------------------------
#  ROS2
# -----------------------------------------------------------------------------
if(DETECTED_ROS2)
  ament_package()
endif()
