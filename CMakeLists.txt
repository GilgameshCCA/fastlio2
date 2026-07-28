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
if(FAST_LIO_BUILD_ROS1)
  find_package(PCL 1.8 REQUIRED)
else()
  find_package(PCL 1.8 REQUIRED COMPONENTS common)
endif()

if(NOT TARGET fast_lio::pcl_common)
  add_library(fast_lio::pcl_common INTERFACE IMPORTED GLOBAL)
  set_target_properties(fast_lio::pcl_common PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${PCL_INCLUDE_DIRS}"
    INTERFACE_SYSTEM_INCLUDE_DIRECTORIES "${PCL_INCLUDE_DIRS}"
    INTERFACE_LINK_LIBRARIES "${PCL_COMMON_LIBRARY}"
  )
endif()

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

set(FAST_LIO_CMAKE_INSTALL_DIR
  "${CMAKE_INSTALL_LIBDIR}/cmake/fast_lio")
install(TARGETS fast_lio_core_preprocess
  EXPORT fast_lioCoreTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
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
  find_program(FAST_LIO_SHA256SUM_EXECUTABLE sha256sum)
  if(NOT FAST_LIO_SHA256SUM_EXECUTABLE)
    message(FATAL_ERROR "sha256sum is required for fixture verification")
  endif()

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

  if(NOT FAST_LIO_BUILD_ROS1)
    add_test(NAME mid360_preprocessor_test
      COMMAND mid360_preprocessor_test
    )
    set_tests_properties(mid360_preprocessor_test PROPERTIES
      WORKING_DIRECTORY
        ${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor
    )
  endif()
endif()

if(FAST_LIO_BUILD_ROS1)
  find_package(PythonLibs REQUIRED)
  find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h"
    HINTS ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  find_package(OpenMP REQUIRED COMPONENTS CXX)
  find_package(Threads REQUIRED)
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

  add_executable(fastlio_mapping
    src/laserMapping.cpp
    include/ikd-Tree/ikd_Tree.cpp
  )
  add_dependencies(fastlio_mapping
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
  )
  target_include_directories(fastlio_mapping PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
    ${PCL_INCLUDE_DIRS}
    ${PYTHON_INCLUDE_DIRS}
    ${MATPLOTLIB_CPP_INCLUDE_DIRS}
  )
  target_compile_definitions(fastlio_mapping PRIVATE
    MP_PROC_NUM=${FAST_LIO_MP_PROC_NUM}
  )
  if(FAST_LIO_MP_ENABLED)
    target_compile_definitions(fastlio_mapping PRIVATE MP_EN)
  endif()
  target_compile_options(fastlio_mapping PRIVATE
    -O3
    -fexceptions
  )
  target_link_libraries(fastlio_mapping PRIVATE
    fast_lio_ros1_mid360_adapter
    fast_lio_ros1_runtime_paths
    OpenMP::OpenMP_CXX
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES}
    ${PYTHON_LIBRARIES}
    Threads::Threads
  )
  if(FAST_LIO_BUILD_TESTS)
    add_executable(legacy_sensor_frontend_characterization_test
      test/legacy_sensor_frontend_characterization_test.cpp
      test/legacy_sensor_frontend_harness.cpp
      test/legacy_sensor_frontend_legacy_bridge.cpp
      include/ikd-Tree/ikd_Tree.cpp
    )
    add_dependencies(legacy_sensor_frontend_characterization_test
      ${${PROJECT_NAME}_EXPORTED_TARGETS}
      ${catkin_EXPORTED_TARGETS}
    )
    target_include_directories(
      legacy_sensor_frontend_characterization_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${catkin_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIR}
      ${PCL_INCLUDE_DIRS}
      ${PYTHON_INCLUDE_DIRS}
      ${MATPLOTLIB_CPP_INCLUDE_DIRS}
    )
    target_compile_definitions(
      legacy_sensor_frontend_characterization_test PRIVATE
      MP_PROC_NUM=${FAST_LIO_MP_PROC_NUM}
    )
    if(FAST_LIO_MP_ENABLED)
      target_compile_definitions(
        legacy_sensor_frontend_characterization_test PRIVATE MP_EN)
    endif()
    target_compile_options(
      legacy_sensor_frontend_characterization_test PRIVATE
      -O3
      -fexceptions
    )
    target_link_libraries(
      legacy_sensor_frontend_characterization_test PRIVATE
      fast_lio_ros1_mid360_adapter
      fast_lio_ros1_runtime_paths
      OpenMP::OpenMP_CXX
      ${catkin_LIBRARIES}
      ${PCL_LIBRARIES}
      ${PYTHON_LIBRARIES}
      Threads::Threads
    )
    fast_lio_enable_sanitizers(
      legacy_sensor_frontend_characterization_test)

    add_executable(legacy_reference_fixture_runner
      test/legacy_reference_fixture_runner.cpp
      test/legacy_reference_protocol.cpp
      test/legacy_reference_csv.cpp
      test/legacy_reference_tabular_output.cpp
      test/legacy_reference_cloud_output.cpp
      test/legacy_reference_output.cpp
      test/legacy_reference_runtime.cpp
      test/legacy_sensor_frontend_legacy_bridge.cpp
      include/ikd-Tree/ikd_Tree.cpp
    )
    add_dependencies(legacy_reference_fixture_runner
      ${${PROJECT_NAME}_EXPORTED_TARGETS}
      ${catkin_EXPORTED_TARGETS}
    )
    target_include_directories(
      legacy_reference_fixture_runner PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${catkin_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIR}
      ${PCL_INCLUDE_DIRS}
      ${PYTHON_INCLUDE_DIRS}
      ${MATPLOTLIB_CPP_INCLUDE_DIRS}
    )
    target_compile_definitions(
      legacy_reference_fixture_runner PRIVATE
      MP_PROC_NUM=${FAST_LIO_MP_PROC_NUM}
    )
    if(FAST_LIO_MP_ENABLED)
      target_compile_definitions(
        legacy_reference_fixture_runner PRIVATE MP_EN)
    endif()
    target_compile_options(
      legacy_reference_fixture_runner PRIVATE
      -O3
      -g
      -fexceptions
      -fno-omit-frame-pointer
    )
    target_link_libraries(
      legacy_reference_fixture_runner PRIVATE
      fast_lio_ros1_mid360_adapter
      fast_lio_ros1_runtime_paths
      OpenMP::OpenMP_CXX
      ${catkin_LIBRARIES}
      ${PCL_LIBRARIES}
      ${PYTHON_LIBRARIES}
      Threads::Threads
    )
    fast_lio_enable_sanitizers(legacy_reference_fixture_runner)

    add_executable(legacy_imu_behavior_audit_test
      test/legacy_imu_behavior_audit_test.cpp
    )
    add_dependencies(legacy_imu_behavior_audit_test
      ${${PROJECT_NAME}_EXPORTED_TARGETS}
      ${catkin_EXPORTED_TARGETS}
    )
    target_include_directories(
      legacy_imu_behavior_audit_test PRIVATE
      ${CMAKE_CURRENT_SOURCE_DIR}/include
      ${catkin_INCLUDE_DIRS}
      ${EIGEN3_INCLUDE_DIR}
      ${PCL_INCLUDE_DIRS}
    )
    target_compile_definitions(
      legacy_imu_behavior_audit_test PRIVATE
      MP_PROC_NUM=${FAST_LIO_MP_PROC_NUM}
    )
    if(FAST_LIO_MP_ENABLED)
      target_compile_definitions(
        legacy_imu_behavior_audit_test PRIVATE MP_EN)
    endif()
    target_compile_options(
      legacy_imu_behavior_audit_test PRIVATE
      -O0
      -g
      -fno-omit-frame-pointer
    )
    target_link_libraries(
      legacy_imu_behavior_audit_test PRIVATE
      OpenMP::OpenMP_CXX
      ${catkin_LIBRARIES}
      ${PCL_LIBRARIES}
      Threads::Threads
    )
    fast_lio_enable_sanitizers(legacy_imu_behavior_audit_test)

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
      runtime_paths_test
      COMMAND "\"$<TARGET_FILE:runtime_paths_test>\""
      DEPENDENCIES runtime_paths_test
    )
    fast_lio_add_catkin_xunit_test(
      mid360_message_adapter_test
      COMMAND "\"$<TARGET_FILE:mid360_message_adapter_test>\""
      DEPENDENCIES mid360_message_adapter_test
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor"
    )
    fast_lio_add_catkin_xunit_test(
      legacy_sensor_frontend_characterization_test
      COMMAND
        "bash \"${CMAKE_CURRENT_SOURCE_DIR}/test/run_legacy_frontend_characterization.sh\" \"$<TARGET_FILE:legacy_sensor_frontend_characterization_test>\" \"$<TARGET_FILE:legacy_imu_behavior_audit_test>\" \"$<TARGET_FILE:legacy_reference_fixture_runner>\" \"${CMAKE_CURRENT_BINARY_DIR}\""
      DEPENDENCIES
        legacy_sensor_frontend_characterization_test
        legacy_imu_behavior_audit_test
        legacy_reference_fixture_runner
      WORKING_DIRECTORY
        "${CMAKE_CURRENT_SOURCE_DIR}/test/data/sensor_frontend"
    )
    fast_lio_add_catkin_xunit_test(
      ros1_node_startup_test
      COMMAND
        "bash \"${CMAKE_CURRENT_SOURCE_DIR}/test/ros1_node_startup_test.sh\" \"$<TARGET_FILE:fastlio_mapping>\""
      DEPENDENCIES fastlio_mapping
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
