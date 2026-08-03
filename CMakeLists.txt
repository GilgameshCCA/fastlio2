cmake_minimum_required(VERSION 3.13)
project(fast_lio VERSION 0.0.0 LANGUAGES C CXX)

option(FAST_LIO_BUILD_ROS1 "Build the ROS 1 node and adapter" ON)
option(FAST_LIO_ENABLE_SANITIZERS
  "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

include(CTest)
include(CMakePackageConfigHelpers)
include(GNUInstallDirs)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING
    "Choose the type of build (Debug, Release, RelWithDebInfo, MinSizeRel)"
    FORCE
  )
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(FAST_LIO_BUILD_TESTS ${BUILD_TESTING})
if(FAST_LIO_BUILD_ROS1
   AND DEFINED CATKIN_ENABLE_TESTING
   AND NOT CATKIN_ENABLE_TESTING)
  set(FAST_LIO_BUILD_TESTS OFF)
endif()

if(FAST_LIO_ENABLE_SANITIZERS
   AND NOT CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  message(FATAL_ERROR
    "FAST_LIO_ENABLE_SANITIZERS requires GCC or Clang")
endif()

find_package(Eigen3 3.1 REQUIRED)
find_package(OpenMP REQUIRED COMPONENTS CXX)
find_package(Threads REQUIRED)
if(FAST_LIO_BUILD_ROS1)
  find_package(PCL 1.8 REQUIRED)
else()
  find_package(PCL 1.8 REQUIRED COMPONENTS common filters)
endif()

include(ProcessorCount)
ProcessorCount(FAST_LIO_PROCESSOR_COUNT)
set(FAST_LIO_MP_PROC_NUM 1)
set(FAST_LIO_MP_ENABLED OFF)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)")
  if(FAST_LIO_PROCESSOR_COUNT GREATER 4)
    set(FAST_LIO_MP_PROC_NUM 3)
    set(FAST_LIO_MP_ENABLED ON)
  elseif(FAST_LIO_PROCESSOR_COUNT GREATER 3)
    set(FAST_LIO_MP_PROC_NUM 2)
    set(FAST_LIO_MP_ENABLED ON)
  endif()
endif()

message(STATUS "Current CPU architecture: ${CMAKE_SYSTEM_PROCESSOR}")
message(STATUS "Processor count: ${FAST_LIO_PROCESSOR_COUNT}")
message(STATUS "Cores used by OpenMP path: ${FAST_LIO_MP_PROC_NUM}")

if(NOT TARGET fast_lio::pcl_common)
  add_library(fast_lio::pcl_common INTERFACE IMPORTED GLOBAL)
  set_target_properties(fast_lio::pcl_common PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${PCL_INCLUDE_DIRS}"
    INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${PCL_INCLUDE_DIRS}"
    INTERFACE_LINK_LIBRARIES "${PCL_COMMON_LIBRARY}"
  )
endif()

# Build-tree-only dependency boundary for the vendored IKFoM headers.
add_library(fast_lio_ikfom_headers INTERFACE)
target_include_directories(fast_lio_ikfom_headers INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_link_libraries(fast_lio_ikfom_headers INTERFACE
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
)

function(fast_lio_enable_sanitizers target_name)
  if(FAST_LIO_ENABLE_SANITIZERS)
    target_compile_options(${target_name} PRIVATE
      -fsanitize=address,undefined
      -fno-omit-frame-pointer
    )
    target_link_options(${target_name} PRIVATE
      -fsanitize=address,undefined
      -fno-omit-frame-pointer
    )
  endif()
endfunction()

add_library(fast_lio_core_preprocess STATIC
  src/core/mid360_preprocessor.cpp
)
target_compile_features(fast_lio_core_preprocess PUBLIC cxx_std_17)
target_include_directories(fast_lio_core_preprocess
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(fast_lio_core_preprocess
  PUBLIC
    Eigen3::Eigen
    fast_lio::pcl_common
)
set_target_properties(fast_lio_core_preprocess PROPERTIES
  EXPORT_NAME core_preprocess
  POSITION_INDEPENDENT_CODE ON
)
fast_lio_enable_sanitizers(fast_lio_core_preprocess)

add_library(fast_lio_core_frontend STATIC
  src/core/sensor_frontend.cpp
  src/core/sensor_frontend_runtime.cpp
)
target_compile_features(fast_lio_core_frontend PUBLIC cxx_std_17)
target_include_directories(fast_lio_core_frontend
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(fast_lio_core_frontend
  PUBLIC
    fast_lio_core_preprocess
)
set_target_properties(fast_lio_core_frontend PROPERTIES
  EXPORT_NAME core_frontend
  POSITION_INDEPENDENT_CODE ON
)
fast_lio_enable_sanitizers(fast_lio_core_frontend)

add_library(fast_lio_core_imu STATIC
  src/core/imu_processor_initialization.cpp
  src/core/imu_processor.cpp
)
target_compile_features(fast_lio_core_imu PUBLIC cxx_std_17)
target_include_directories(fast_lio_core_imu
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/core>
)
target_link_libraries(fast_lio_core_imu
  PUBLIC
    fast_lio_ikfom_headers
    fast_lio::pcl_common
)
set_target_properties(fast_lio_core_imu PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)
fast_lio_enable_sanitizers(fast_lio_core_imu)

set(FAST_LIO_CORE_MAPPING_SOURCES
  src/core/local_map.cpp
  src/core/mapping_engine.cpp
  src/core/scan_to_map.cpp
  include/ikd-Tree/ikd_Tree.cpp
)

# Applies identical algorithm build settings to one mapping archive.
function(fast_lio_configure_mapping_core target_name)
  target_compile_features(${target_name} PUBLIC cxx_std_17)
  target_include_directories(${target_name}
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src/core>
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_link_libraries(${target_name}
    PUBLIC
      fast_lio_core_imu
    PRIVATE
      Eigen3::Eigen
      fast_lio::pcl_common
      OpenMP::OpenMP_CXX
      ${PCL_LIBRARIES}
      Threads::Threads
  )
  target_compile_definitions(${target_name} PRIVATE
    MP_PROC_NUM=${FAST_LIO_MP_PROC_NUM}
  )
  if(FAST_LIO_MP_ENABLED)
    target_compile_definitions(${target_name} PRIVATE MP_EN)
  endif()
  set_target_properties(${target_name} PROPERTIES
    POSITION_INDEPENDENT_CODE ON
  )
  fast_lio_enable_sanitizers(${target_name})
endfunction()

add_library(fast_lio_core_mapping STATIC
  ${FAST_LIO_CORE_MAPPING_SOURCES}
)
fast_lio_configure_mapping_core(fast_lio_core_mapping)
get_target_property(
  FAST_LIO_MAPPING_PRODUCTION_DEFINITIONS
  fast_lio_core_mapping
  COMPILE_DEFINITIONS
)
if("FAST_LIO_MAPPING_ENGINE_TESTING"
   IN_LIST FAST_LIO_MAPPING_PRODUCTION_DEFINITIONS)
  message(FATAL_ERROR
    "fast_lio_core_mapping must keep the production class definition")
endif()

add_library(fast_lio_core SHARED
  src/core/estimation_session.cpp
  src/core/fast_lio_config_validation.cpp
  src/core/fast_lio_core.cpp
  src/core/fast_lio_core_worker.cpp
  src/core/result_pool.cpp
  src/core/result_pool_materialization.cpp
)
target_compile_features(fast_lio_core PUBLIC cxx_std_17)
target_compile_definitions(fast_lio_core PRIVATE
  FAST_LIO_CORE_BUILDING_LIBRARY
)
target_include_directories(fast_lio_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
)
target_link_libraries(fast_lio_core
  PUBLIC
    Eigen3::Eigen
    fast_lio::pcl_common
  PRIVATE
    fast_lio_core_frontend
    fast_lio_core_mapping
    Threads::Threads
)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"
   AND UNIX
   AND NOT APPLE)
  target_link_options(fast_lio_core PRIVATE
    "LINKER:--exclude-libs,ALL"
    "LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/cmake/fast_lio_core.map"
  )
endif()
set_target_properties(fast_lio_core PROPERTIES
  EXPORT_NAME core
  CXX_VISIBILITY_PRESET hidden
  VISIBILITY_INLINES_HIDDEN YES
)
fast_lio_enable_sanitizers(fast_lio_core)

set(FAST_LIO_CMAKE_INSTALL_DIR
  "${CMAKE_INSTALL_LIBDIR}/cmake/fast_lio")
install(TARGETS
    fast_lio_core
    fast_lio_core_preprocess
    fast_lio_core_frontend
  EXPORT fast_lioCoreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/fast_lio/
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}/fast_lio
)
if(NOT FAST_LIO_BUILD_ROS1)
  install(EXPORT fast_lioCoreTargets
    FILE fast_lioCoreTargets.cmake
    NAMESPACE fast_lio::
    DESTINATION ${FAST_LIO_CMAKE_INSTALL_DIR}
  )
  configure_package_config_file(
    cmake/fast_lioConfig.cmake.in
    "${CMAKE_CURRENT_BINARY_DIR}/fast_lioConfig.cmake"
    INSTALL_DESTINATION ${FAST_LIO_CMAKE_INSTALL_DIR}
  )
  write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/fast_lioConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
  )
  install(FILES
      "${CMAKE_CURRENT_BINARY_DIR}/fast_lioConfig.cmake"
      "${CMAKE_CURRENT_BINARY_DIR}/fast_lioConfigVersion.cmake"
    DESTINATION ${FAST_LIO_CMAKE_INSTALL_DIR}
  )
endif()

if(FAST_LIO_BUILD_TESTS)
  find_package(Python3 3.6 REQUIRED COMPONENTS Interpreter)
  find_program(FAST_LIO_SHA256SUM_EXECUTABLE sha256sum)
  if(NOT FAST_LIO_SHA256SUM_EXECUTABLE)
    message(FATAL_ERROR "sha256sum is required for fixture verification")
  endif()
  add_library(fast_lio_core_mapping_testable STATIC
    ${FAST_LIO_CORE_MAPPING_SOURCES}
  )
  fast_lio_configure_mapping_core(fast_lio_core_mapping_testable)
  target_compile_definitions(fast_lio_core_mapping_testable PUBLIC
    FAST_LIO_MAPPING_ENGINE_TESTING
  )

  add_library(fast_lio_core_frontend_testable STATIC
    src/core/sensor_frontend.cpp
    src/core/sensor_frontend_runtime.cpp
    src/core/sensor_frontend_test_access.cpp
  )
  target_compile_features(fast_lio_core_frontend_testable PUBLIC cxx_std_17)
  target_compile_definitions(fast_lio_core_frontend_testable PUBLIC
    FAST_LIO_SENSOR_FRONTEND_TESTING
  )
  target_include_directories(fast_lio_core_frontend_testable PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_link_libraries(fast_lio_core_frontend_testable
    PUBLIC
      fast_lio_core_preprocess
  )
  fast_lio_enable_sanitizers(fast_lio_core_frontend_testable)

  add_library(fast_lio_core_testable STATIC
    src/core/estimation_session.cpp
    src/core/fast_lio_config_validation.cpp
    src/core/fast_lio_core.cpp
    src/core/fast_lio_core_worker.cpp
    src/core/fast_lio_core_test_hooks.cpp
    src/core/result_pool.cpp
    src/core/result_pool_materialization.cpp
  )
  target_compile_features(fast_lio_core_testable PUBLIC cxx_std_17)
  target_compile_definitions(fast_lio_core_testable PRIVATE
    FAST_LIO_CORE_BUILDING_LIBRARY
    FAST_LIO_CORE_TESTING
  )
  target_include_directories(fast_lio_core_testable
    PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/include
    PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(fast_lio_core_testable
    PUBLIC
      Eigen3::Eigen
      fast_lio::pcl_common
    PRIVATE
      fast_lio_core_frontend
      fast_lio_core_mapping_testable
      Threads::Threads
  )
  fast_lio_enable_sanitizers(fast_lio_core_testable)

  add_executable(mid360_preprocessor_test
    test/mid360_preprocessor_test.cpp
  )
  target_compile_definitions(mid360_preprocessor_test PRIVATE
    FAST_LIO_SHA256SUM_EXECUTABLE="${FAST_LIO_SHA256SUM_EXECUTABLE}"
  )
  target_link_libraries(mid360_preprocessor_test PRIVATE
    fast_lio_core_preprocess
  )
  fast_lio_enable_sanitizers(mid360_preprocessor_test)

  add_executable(fast_lio_core_api_test
    test/fast_lio_config_header_test.cpp
    test/fast_lio_core_api_test.cpp
    test/fast_lio_result_header_test.cpp
  )
  target_link_libraries(fast_lio_core_api_test PRIVATE
    fast_lio_core
  )
  fast_lio_enable_sanitizers(fast_lio_core_api_test)

  add_executable(fast_lio_core_lifecycle_test
    test/fast_lio_core_lifecycle_test.cpp
    test/fast_lio_core_lifecycle_basic_test.cpp
    test/fast_lio_core_lifecycle_test_support.cpp
    test/fast_lio_core_start_test.cpp
    test/fast_lio_core_stop_test.cpp
  )
  target_include_directories(fast_lio_core_lifecycle_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(fast_lio_core_lifecycle_test PRIVATE
    fast_lio_core_testable
  )
  fast_lio_enable_sanitizers(fast_lio_core_lifecycle_test)

  add_executable(fast_lio_core_concurrency_test
    test/fast_lio_core_concurrency_test.cpp
    test/fast_lio_core_lifecycle_test_support.cpp
  )
  target_include_directories(fast_lio_core_concurrency_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(fast_lio_core_concurrency_test PRIVATE
    fast_lio_core_testable
  )
  fast_lio_enable_sanitizers(fast_lio_core_concurrency_test)

  add_executable(fast_lio_core_session_transition_test
    test/fast_lio_core_session_transition_test.cpp
    test/fast_lio_core_session_pre_anchor_test.cpp
    test/fast_lio_core_session_replacement_test.cpp
    test/fast_lio_core_session_test_support.cpp
    test/fast_lio_core_lifecycle_test_support.cpp
  )
  target_include_directories(
    fast_lio_core_session_transition_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(
    fast_lio_core_session_transition_test PRIVATE
      fast_lio_core_testable
  )
  fast_lio_enable_sanitizers(
    fast_lio_core_session_transition_test)

  add_executable(fast_lio_core_fault_test
    test/fast_lio_core_fault_test.cpp
    test/fast_lio_core_mapping_fault_test.cpp
    test/fast_lio_core_event_fault_test.cpp
    test/fast_lio_core_fault_test_support.cpp
    test/fast_lio_core_session_test_support.cpp
    test/fast_lio_core_lifecycle_test_support.cpp
  )
  target_include_directories(fast_lio_core_fault_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(fast_lio_core_fault_test PRIVATE
    fast_lio_core_testable
  )
  fast_lio_enable_sanitizers(fast_lio_core_fault_test)

  add_executable(fast_lio_core_result_pool_test
    test/fast_lio_core_result_pool_test.cpp
    test/fast_lio_core_pool_start_test.cpp
    test/fast_lio_core_backpressure_test.cpp
    test/fast_lio_core_result_callback_fault_test.cpp
    test/fast_lio_core_result_callback_test_support.cpp
    test/fast_lio_core_result_pool_long_run_test.cpp
    test/fast_lio_core_result_materialization_test.cpp
    test/fast_lio_result_materialization_test.cpp
    test/fast_lio_core_fault_test_support.cpp
    test/fast_lio_core_session_test_support.cpp
    test/fast_lio_core_lifecycle_test_support.cpp
  )
  target_include_directories(fast_lio_core_result_pool_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(fast_lio_core_result_pool_test PRIVATE
    fast_lio_core_testable
  )
  fast_lio_enable_sanitizers(fast_lio_core_result_pool_test)

  add_executable(fast_lio_core_integration_test
    test/fast_lio_core_integration_test.cpp
    test/fast_lio_core_integration_test_support.cpp
    test/fast_lio_core_numeric_integration_test.cpp
    test/fast_lio_core_lifecycle_test_support.cpp
    test/fast_lio_core_session_test_support.cpp
    test/sensor_frontend_fixture_data.cpp
  )
  target_include_directories(fast_lio_core_integration_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(fast_lio_core_integration_test PRIVATE
    fast_lio_core_testable
  )
  fast_lio_enable_sanitizers(fast_lio_core_integration_test)

  add_executable(sensor_frontend_test
    test/sensor_frontend_test.cpp
    test/sensor_frontend_capacity_test.cpp
    test/sensor_frontend_epoch_test.cpp
    test/sensor_frontend_fixture_data.cpp
    test/sensor_frontend_fixture_test.cpp
    test/sensor_frontend_grouping_test.cpp
    test/sensor_frontend_long_run_test.cpp
    test/sensor_frontend_reset_test.cpp
    test/sensor_frontend_runtime_access_test.cpp
    test/sensor_frontend_validation_test.cpp
  )
  target_compile_definitions(sensor_frontend_test PRIVATE
    FAST_LIO_SHA256SUM_EXECUTABLE="${FAST_LIO_SHA256SUM_EXECUTABLE}"
  )
  target_include_directories(sensor_frontend_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(sensor_frontend_test PRIVATE
    fast_lio_core_frontend_testable
  )
  fast_lio_enable_sanitizers(sensor_frontend_test)

  add_executable(imu_processor_test
    test/imu_processor_capacity_test.cpp
    test/imu_processor_configuration_fault_test.cpp
    test/imu_processor_fixture_cloud.cpp
    test/imu_processor_fixture_data.cpp
    test/imu_processor_fixture_filter.cpp
    test/imu_processor_fixture_setup.cpp
    test/imu_processor_fixture_test.cpp
    test/imu_processor_initialization_fault_test.cpp
    test/imu_processor_initialization_test.cpp
    test/imu_processor_propagation_test.cpp
    test/imu_processor_snapshot_test_support.cpp
    test/imu_processor_test.cpp
    test/imu_processor_test_support.cpp
    test/sensor_frontend_fixture_data.cpp
    test/use_ikfom_odr_probe.cpp
  )
  target_compile_definitions(imu_processor_test PRIVATE
    FAST_LIO_SHA256SUM_EXECUTABLE="${FAST_LIO_SHA256SUM_EXECUTABLE}"
    FAST_LIO_IMU_PROCESSOR_TESTING
  )
  target_link_libraries(imu_processor_test PRIVATE
    fast_lio_core_imu
  )
  fast_lio_enable_sanitizers(imu_processor_test)

  add_executable(mapping_engine_test
    test/mapping_engine_test.cpp
    test/mapping_engine_api_test.cpp
    test/mapping_engine_process_test.cpp
    test/mapping_fixture_support.cpp
    test/imu_processor_fixture_cloud.cpp
    test/imu_processor_fixture_data.cpp
    test/imu_processor_fixture_filter.cpp
    test/imu_processor_fixture_setup.cpp
    test/mapping_iekf_test.cpp
    test/mapping_local_map_long_run_test.cpp
    test/mapping_local_map_test.cpp
    test/mapping_math_test.cpp
    test/mapping_math_odr_probe.cpp
    test/mapping_scan_to_map_test.cpp
    test/sensor_frontend_fixture_data.cpp
  )
  target_compile_definitions(mapping_engine_test PRIVATE
    FAST_LIO_SHA256SUM_EXECUTABLE="${FAST_LIO_SHA256SUM_EXECUTABLE}"
    FAST_LIO_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
  )
  target_include_directories(mapping_engine_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(mapping_engine_test PRIVATE
    fast_lio_core_mapping_testable
  )
  fast_lio_enable_sanitizers(mapping_engine_test)

  add_executable(phase6_allocation_counter_test
    test/phase6_allocation_counter.cpp
    test/phase6_allocation_counter_test.cpp
  )
  target_include_directories(phase6_allocation_counter_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test
  )
  target_link_libraries(phase6_allocation_counter_test PRIVATE
    OpenMP::OpenMP_CXX
    Threads::Threads
  )
  fast_lio_enable_sanitizers(phase6_allocation_counter_test)

  add_executable(phase6_allocation_scope_probe
    test/phase6_allocation_counter.cpp
    test/phase6_allocation_scope_probe.cpp
  )
  target_include_directories(phase6_allocation_scope_probe PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_compile_definitions(phase6_allocation_scope_probe PRIVATE
    MP_PROC_NUM=${FAST_LIO_MP_PROC_NUM}
  )
  target_link_libraries(phase6_allocation_scope_probe PRIVATE
    fast_lio_core_mapping_testable
  )
  fast_lio_enable_sanitizers(phase6_allocation_scope_probe)

  add_executable(phase6_ikd_query_allocation_test
    test/phase6_allocation_counter.cpp
    test/phase6_ikd_query_allocation_test.cpp
  )
  target_include_directories(phase6_ikd_query_allocation_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/test
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_link_libraries(phase6_ikd_query_allocation_test PRIVATE
    fast_lio_core_mapping_testable
  )
  fast_lio_enable_sanitizers(phase6_ikd_query_allocation_test)

  add_executable(phase6_ikd_rebuild_log_capacity_test
    test/phase6_ikd_rebuild_log_capacity_test.cpp
  )
  target_include_directories(phase6_ikd_rebuild_log_capacity_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_link_libraries(phase6_ikd_rebuild_log_capacity_test PRIVATE
    fast_lio_core_mapping_testable
  )
  fast_lio_enable_sanitizers(phase6_ikd_rebuild_log_capacity_test)

  add_executable(phase6_ikd_concurrency_test
    test/phase6_ikd_concurrency_test.cpp
  )
  target_include_directories(phase6_ikd_concurrency_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_link_libraries(phase6_ikd_concurrency_test PRIVATE
    fast_lio_core_mapping_testable
  )
  fast_lio_enable_sanitizers(phase6_ikd_concurrency_test)

  add_executable(phase6_map_capacity_test
    test/phase6_map_capacity_test.cpp
  )
  target_include_directories(phase6_map_capacity_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
  )
  target_link_libraries(phase6_map_capacity_test PRIVATE
    fast_lio_core_mapping_testable
  )
  fast_lio_enable_sanitizers(phase6_map_capacity_test)

  add_executable(phase6_map_long_run_test
    test/phase6_core_session_memory_metrics.cpp
    test/phase6_map_long_run_test.cpp
  )
  target_include_directories(phase6_map_long_run_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_link_libraries(phase6_map_long_run_test PRIVATE
    fast_lio_core_mapping_testable
  )
  if(FAST_LIO_ENABLE_SANITIZERS)
    target_compile_definitions(phase6_map_long_run_test PRIVATE
      FAST_LIO_PHASE6_SANITIZER_BUILD
    )
  endif()
  fast_lio_enable_sanitizers(phase6_map_long_run_test)

  add_executable(phase6_core_session_memory_test
    test/fast_lio_core_lifecycle_test_support.cpp
    test/fast_lio_core_session_test_support.cpp
    test/phase6_core_session_envelope_test.cpp
    test/phase6_core_session_memory_metrics.cpp
    test/phase6_core_session_memory_test.cpp
  )
  target_include_directories(phase6_core_session_memory_test PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
  )
  target_link_libraries(phase6_core_session_memory_test PRIVATE
    fast_lio_core_testable
  )
  if(FAST_LIO_ENABLE_SANITIZERS)
    target_compile_definitions(phase6_core_session_memory_test PRIVATE
      FAST_LIO_PHASE6_SANITIZER_BUILD
    )
  endif()
  fast_lio_enable_sanitizers(phase6_core_session_memory_test)

  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang"
     AND NOT FAST_LIO_ENABLE_SANITIZERS)
    add_executable(phase6_ikd_concurrency_tsan_test EXCLUDE_FROM_ALL
      test/phase6_ikd_concurrency_test.cpp
      include/ikd-Tree/ikd_Tree.cpp
    )
    target_compile_definitions(phase6_ikd_concurrency_tsan_test PRIVATE
      FAST_LIO_MAPPING_ENGINE_TESTING
    )
    target_include_directories(phase6_ikd_concurrency_tsan_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${CMAKE_CURRENT_SOURCE_DIR}/include/ikd-Tree
    )
    target_link_libraries(phase6_ikd_concurrency_tsan_test PRIVATE
      Eigen3::Eigen
      fast_lio::pcl_common
      ${PCL_LIBRARIES}
      Threads::Threads
    )
    target_compile_options(phase6_ikd_concurrency_tsan_test PRIVATE
      -fsanitize=thread
      -fno-omit-frame-pointer
    )
    target_link_options(phase6_ikd_concurrency_tsan_test PRIVATE
      -fsanitize=thread
      -fno-omit-frame-pointer
    )
  endif()

  if(NOT FAST_LIO_BUILD_ROS1)
    add_test(NAME mid360_preprocessor_test
      COMMAND mid360_preprocessor_test
    )
    add_test(NAME fast_lio_core_api_test
      COMMAND fast_lio_core_api_test
    )
    add_test(NAME fast_lio_core_install_test
      COMMAND ${CMAKE_COMMAND}
        -DFAST_LIO_SOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
        -DFAST_LIO_INSTALL_TEST_ROOT=${CMAKE_CURRENT_BINARY_DIR}/fast_lio_install_test
        -P ${CMAKE_CURRENT_SOURCE_DIR}/test/verify_core_install.cmake
    )
    add_test(NAME fast_lio_core_lifecycle_test
      COMMAND fast_lio_core_lifecycle_test
    )
    add_test(NAME fast_lio_core_concurrency_test
      COMMAND fast_lio_core_concurrency_test
    )
    add_test(NAME fast_lio_core_session_transition_test
      COMMAND fast_lio_core_session_transition_test
    )
    add_test(NAME fast_lio_core_fault_test
      COMMAND fast_lio_core_fault_test
    )
    add_test(NAME fast_lio_core_result_pool_test
      COMMAND fast_lio_core_result_pool_test
    )
    add_test(NAME fast_lio_core_integration_test
      COMMAND fast_lio_core_integration_test
    )
    set_tests_properties(fast_lio_core_integration_test PROPERTIES
      WORKING_DIRECTORY
        ${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend
    )
    set_tests_properties(mid360_preprocessor_test PROPERTIES
      WORKING_DIRECTORY
        ${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor
    )
    add_test(NAME sensor_frontend_test
      COMMAND sensor_frontend_test
    )
    add_test(NAME imu_processor_test
      COMMAND imu_processor_test
    )
    add_test(NAME mapping_engine_test
      COMMAND mapping_engine_test
    )
    add_test(NAME fast_lio_phase4_reference_test
      COMMAND
        "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/test/verify_phase4_reference.py"
        --build-dir "${CMAKE_CURRENT_BINARY_DIR}"
        --repetitions 1
    )
    add_test(NAME phase6_memory_data_test
      COMMAND
        "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/test/phase6_memory_data_test.py"
        --source-dir "${CMAKE_CURRENT_SOURCE_DIR}"
    )
    add_test(NAME phase6_monitor_process_memory_test
      COMMAND
        "${Python3_EXECUTABLE}"
        "${CMAKE_CURRENT_SOURCE_DIR}/test/phase6_monitor_process_memory_test.py"
    )
    add_test(NAME phase6_allocation_counter_test
      COMMAND phase6_allocation_counter_test
    )
    add_test(NAME phase6_allocation_scope_probe
      COMMAND phase6_allocation_scope_probe
    )
    add_test(NAME phase6_ikd_query_allocation_test
      COMMAND phase6_ikd_query_allocation_test
    )
    add_test(NAME phase6_ikd_rebuild_log_capacity_test
      COMMAND phase6_ikd_rebuild_log_capacity_test
    )
    add_test(NAME phase6_ikd_concurrency_test
      COMMAND phase6_ikd_concurrency_test
    )
    add_test(NAME phase6_map_capacity_test
      COMMAND phase6_map_capacity_test
    )
    add_test(NAME phase6_map_long_run_test
      COMMAND phase6_map_long_run_test --structure-only
    )
    if(NOT FAST_LIO_ENABLE_SANITIZERS)
      set(PHASE6_MAP_MEMORY_TESTS)
      foreach(REPETITION RANGE 1 3)
        set(TEST_NAME
          phase6_map_long_run_memory_repetition_${REPETITION}
        )
        add_test(NAME ${TEST_NAME}
          COMMAND
            phase6_map_long_run_test
            --memory-repetition-${REPETITION}
        )
        list(APPEND PHASE6_MAP_MEMORY_TESTS ${TEST_NAME})
      endforeach()
      set_tests_properties(${PHASE6_MAP_MEMORY_TESTS} PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        TIMEOUT 900
        RUN_SERIAL TRUE
      )
    endif()
    add_test(NAME phase6_core_session_memory_test
      COMMAND phase6_core_session_memory_test
    )
    if(NOT FAST_LIO_ENABLE_SANITIZERS)
      set(PHASE6_SESSION_MEMORY_TESTS)
      foreach(REPETITION RANGE 1 3)
        set(TEST_NAME
          phase6_core_session_memory_repetition_${REPETITION}
        )
        add_test(NAME ${TEST_NAME}
          COMMAND
            phase6_core_session_memory_test
            --gtest_filter=CoreSessionMemoryTest.RepeatedReplacementEnvelope
        )
        list(APPEND PHASE6_SESSION_MEMORY_TESTS ${TEST_NAME})
      endforeach()
      set_tests_properties(${PHASE6_SESSION_MEMORY_TESTS} PROPERTIES
        WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
        TIMEOUT 900
        RUN_SERIAL TRUE
      )
    endif()
    set_tests_properties(fast_lio_phase4_reference_test PROPERTIES
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )
    set_tests_properties(
      phase6_memory_data_test
      phase6_monitor_process_memory_test
      phase6_allocation_counter_test
      phase6_allocation_scope_probe
      phase6_ikd_query_allocation_test
      phase6_ikd_rebuild_log_capacity_test
      phase6_map_capacity_test
      phase6_map_long_run_test
      phase6_core_session_memory_test
      PROPERTIES
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )
    set_tests_properties(
      sensor_frontend_test
      imu_processor_test
      PROPERTIES WORKING_DIRECTORY
        ${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend
    )
    set_tests_properties(mapping_engine_test PROPERTIES
      WORKING_DIRECTORY
        ${CMAKE_CURRENT_SOURCE_DIR}/test/data/mapping_engine
    )
  endif()
endif()

if(FAST_LIO_BUILD_ROS1)
  find_package(PythonLibs REQUIRED)
  find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h"
    HINTS ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  find_package(Boost REQUIRED COMPONENTS filesystem system)
  find_package(catkin REQUIRED COMPONENTS
    geometry_msgs
    nav_msgs
    sensor_msgs
    roscpp
    rospy
    std_msgs
    pcl_conversions
    pcl_ros
    tf
    livox_ros_driver
    message_generation
  )

  add_message_files(
    FILES
      Pose6D.msg
  )
  generate_messages(
    DEPENDENCIES
      geometry_msgs
  )

  catkin_package(
    INCLUDE_DIRS
      include
    LIBRARIES
      fast_lio_core
      fast_lio_core_frontend
      fast_lio_core_preprocess
    CATKIN_DEPENDS
      geometry_msgs
      nav_msgs
      roscpp
      rospy
      std_msgs
      message_runtime
    DEPENDS
      EIGEN3
      PCL
  )

  add_library(fast_lio_ros1_runtime_paths STATIC
    src/ros1/runtime_paths.cpp
  )
  target_include_directories(fast_lio_ros1_runtime_paths
    PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(fast_lio_ros1_runtime_paths
    PUBLIC
      Boost::filesystem
      Boost::system
  )
  fast_lio_enable_sanitizers(fast_lio_ros1_runtime_paths)

  add_library(fast_lio_ros1_mid360_adapter STATIC
    src/ros1/mid360_message_adapter.cpp
  )
  add_dependencies(fast_lio_ros1_mid360_adapter
    ${catkin_EXPORTED_TARGETS}
  )
  target_include_directories(fast_lio_ros1_mid360_adapter
    PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_include_directories(fast_lio_ros1_mid360_adapter
    SYSTEM PUBLIC
      ${catkin_INCLUDE_DIRS}
  )
  target_link_libraries(fast_lio_ros1_mid360_adapter
    PUBLIC
      fast_lio_core_preprocess
      ${catkin_LIBRARIES}
  )
  fast_lio_enable_sanitizers(fast_lio_ros1_mid360_adapter)

  add_library(fast_lio_ros1_imu_adapter STATIC
    src/ros1/imu_message_adapter.cpp
  )
  add_dependencies(fast_lio_ros1_imu_adapter
    ${catkin_EXPORTED_TARGETS}
  )
  target_include_directories(fast_lio_ros1_imu_adapter
    PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_include_directories(fast_lio_ros1_imu_adapter
    SYSTEM PUBLIC
      ${catkin_INCLUDE_DIRS}
  )
  target_link_libraries(fast_lio_ros1_imu_adapter
    PUBLIC
      fast_lio_core_frontend
      ${catkin_LIBRARIES}
  )
  fast_lio_enable_sanitizers(fast_lio_ros1_imu_adapter)

  add_library(fast_lio_ros1_frontend_pipeline STATIC
    src/ros1/frontend_pipeline.cpp
  )
  target_include_directories(fast_lio_ros1_frontend_pipeline
    PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(fast_lio_ros1_frontend_pipeline
    PUBLIC
      fast_lio_core_frontend
      fast_lio_core_imu
      fast_lio_core_mapping
    PRIVATE
      fast_lio_ros1_mid360_adapter
  )
  fast_lio_enable_sanitizers(fast_lio_ros1_frontend_pipeline)

  add_library(fast_lio_ros1_mapping_result_adapter STATIC
    src/ros1/mapping_result_adapter.cpp
  )
  add_dependencies(fast_lio_ros1_mapping_result_adapter
    ${catkin_EXPORTED_TARGETS}
  )
  target_include_directories(fast_lio_ros1_mapping_result_adapter
    PUBLIC
      ${CMAKE_CURRENT_SOURCE_DIR}/src
    SYSTEM PUBLIC
      ${catkin_INCLUDE_DIRS}
  )
  target_link_libraries(fast_lio_ros1_mapping_result_adapter
    PUBLIC
      fast_lio_core_mapping
      ${catkin_LIBRARIES}
  )
  fast_lio_enable_sanitizers(fast_lio_ros1_mapping_result_adapter)

  if(FAST_LIO_BUILD_TESTS)
    add_executable(runtime_paths_test
      test/runtime_paths_test.cpp
    )
    target_include_directories(runtime_paths_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/src
    )
    target_link_libraries(runtime_paths_test PRIVATE
      fast_lio_ros1_runtime_paths
    )
    fast_lio_enable_sanitizers(runtime_paths_test)

    add_executable(mid360_message_adapter_test
      test/mid360_message_adapter_test.cpp
    )
    add_dependencies(mid360_message_adapter_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(mid360_message_adapter_test PRIVATE
      fast_lio_ros1_mid360_adapter
    )
    fast_lio_enable_sanitizers(mid360_message_adapter_test)

    add_executable(imu_message_adapter_test
      test/imu_message_adapter_test.cpp
    )
    add_dependencies(imu_message_adapter_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_include_directories(imu_message_adapter_test SYSTEM PRIVATE
      ${catkin_INCLUDE_DIRS}
    )
    target_link_libraries(imu_message_adapter_test PRIVATE
      fast_lio_ros1_imu_adapter
    )
    fast_lio_enable_sanitizers(imu_message_adapter_test)

    add_executable(ros1_frontend_pipeline_test
      test/ros1_frontend_combination_test.cpp
      test/ros1_frontend_combination_test_support.cpp
      test/ros1_frontend_coordinator_test.cpp
      test/ros1_frontend_pipeline_test.cpp
      test/mapping_result_adapter_test.cpp
    )
    add_dependencies(ros1_frontend_pipeline_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(ros1_frontend_pipeline_test PRIVATE
      fast_lio_core_frontend
      fast_lio_core_mapping
      fast_lio_ros1_frontend_pipeline
      fast_lio_ros1_imu_adapter
      fast_lio_ros1_mapping_result_adapter
      fast_lio_ros1_mid360_adapter
    )
    fast_lio_enable_sanitizers(ros1_frontend_pipeline_test)

  endif()

  add_executable(fastlio_mapping
    src/laserMapping.cpp
  )
  add_dependencies(fastlio_mapping
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
  )
  target_include_directories(fastlio_mapping PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${PCL_INCLUDE_DIRS}
    ${PYTHON_INCLUDE_DIRS}
    ${MATPLOTLIB_CPP_INCLUDE_DIRS}
  )
  target_compile_options(fastlio_mapping PRIVATE
    -O3
    -fexceptions
  )
  target_link_libraries(fastlio_mapping PRIVATE
    fast_lio_core_mapping
    fast_lio_ros1_frontend_pipeline
    fast_lio_ros1_imu_adapter
    fast_lio_ros1_mapping_result_adapter
    fast_lio_ros1_mid360_adapter
    fast_lio_ros1_runtime_paths
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES}
    ${PYTHON_LIBRARIES}
  )
  if(FAST_LIO_BUILD_TESTS)
    # Registers one existing test command with catkin's xUnit pipeline.
    # COMMAND and DEPENDENCIES are required; WORKING_DIRECTORY is optional.
    # Configuration fails on missing or unknown arguments.
    # Example:
    #   fast_lio_add_catkin_xunit_test(
    #     core COMMAND "\"$<TARGET_FILE:core_test>\""
    #     DEPENDENCIES core_test)
    function(fast_lio_add_catkin_xunit_test test_name)
      cmake_parse_arguments(
        TEST "" "COMMAND;WORKING_DIRECTORY" "DEPENDENCIES" ${ARGN})
      if(NOT TEST_COMMAND
         OR NOT TEST_DEPENDENCIES
         OR TEST_UNPARSED_ARGUMENTS)
        message(FATAL_ERROR
          "fast_lio_add_catkin_xunit_test requires COMMAND and DEPENDENCIES")
      endif()

      set(xunit_filename "fast_lio-${test_name}.xml")
      set(xunit_path
        "${CATKIN_TEST_RESULTS_DIR}/${PROJECT_NAME}/${xunit_filename}")
      set(test_runner
        "\"${PYTHON_EXECUTABLE}\" "
        "\"${CMAKE_CURRENT_SOURCE_DIR}/test/run_test_with_xunit.py\" "
        "--output \"${xunit_path}\" --name \"${test_name}\" -- "
        "${TEST_COMMAND}"
      )
      string(CONCAT test_runner ${test_runner})

      set(catkin_test_arguments
        COMMAND "${test_runner}"
        DEPENDENCIES ${TEST_DEPENDENCIES}
      )
      if(TEST_WORKING_DIRECTORY)
        list(APPEND catkin_test_arguments
          WORKING_DIRECTORY "${TEST_WORKING_DIRECTORY}")
      endif()
      catkin_run_tests_target(
        "fast_lio" "${test_name}" "${xunit_filename}"
        ${catkin_test_arguments}
      )
      add_dependencies(tests ${TEST_DEPENDENCIES})
    endfunction()

    fast_lio_add_catkin_xunit_test(
      mid360_preprocessor_test
      COMMAND "\"$<TARGET_FILE:mid360_preprocessor_test>\""
      DEPENDENCIES mid360_preprocessor_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor"
    )
    fast_lio_add_catkin_xunit_test(
      sensor_frontend_test
      COMMAND "\"$<TARGET_FILE:sensor_frontend_test>\""
      DEPENDENCIES sensor_frontend_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend"
    )
    fast_lio_add_catkin_xunit_test(
      imu_processor_test
      COMMAND "\"$<TARGET_FILE:imu_processor_test>\""
      DEPENDENCIES imu_processor_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend"
    )
    fast_lio_add_catkin_xunit_test(
      runtime_paths_test
      COMMAND
        "bash \"${CMAKE_CURRENT_SOURCE_DIR}/test/run_runtime_paths_and_interface_guard.sh\" \"$<TARGET_FILE:runtime_paths_test>\" \"${CATKIN_DEVEL_PREFIX}/setup.bash\""
      DEPENDENCIES runtime_paths_test
      WORKING_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}"
    )
    fast_lio_add_catkin_xunit_test(
      mid360_message_adapter_test
      COMMAND "\"$<TARGET_FILE:mid360_message_adapter_test>\""
      DEPENDENCIES mid360_message_adapter_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor"
    )
    fast_lio_add_catkin_xunit_test(
      imu_message_adapter_test
      COMMAND "\"$<TARGET_FILE:imu_message_adapter_test>\""
      DEPENDENCIES imu_message_adapter_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend"
    )
    fast_lio_add_catkin_xunit_test(
      ros1_frontend_pipeline_test
      COMMAND "\"$<TARGET_FILE:ros1_frontend_pipeline_test>\""
      DEPENDENCIES ros1_frontend_pipeline_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend"
    )
    fast_lio_add_catkin_xunit_test(
      ros1_node_startup_test
      COMMAND
        "bash \"${CMAKE_CURRENT_SOURCE_DIR}/test/ros1_node_startup_test.sh\" \"$<TARGET_FILE:fastlio_mapping>\""
      DEPENDENCIES fastlio_mapping
      WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    )
    set_tests_properties(
      _ctest_fast_lio_fast_lio_ros1_node_startup_test
      PROPERTIES TIMEOUT 20
    )
  endif()

  fast_lio_enable_sanitizers(fastlio_mapping)

  install(TARGETS
      fastlio_mapping
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  )
  install(DIRECTORY
      config
      launch
      rviz_cfg
    DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  )
endif()
