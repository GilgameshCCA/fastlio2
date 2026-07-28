cmake_minimum_required(VERSION 3.13)
project(fast_lio LANGUAGES C CXX)

option(FAST_LIO_BUILD_ROS1 "Build the temporary ROS 1 regression node" ON)
option(FAST_LIO_ENABLE_SANITIZERS
  "Enable AddressSanitizer and UndefinedBehaviorSanitizer" OFF)

include(CTest)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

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
target_include_directories(fast_lio_core_preprocess
  PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_include_directories(fast_lio_core_preprocess
  SYSTEM PUBLIC
    ${PCL_INCLUDE_DIRS}
)
target_link_libraries(fast_lio_core_preprocess
  PUBLIC
    Eigen3::Eigen
    ${PCL_COMMON_LIBRARY}
)
fast_lio_enable_sanitizers(fast_lio_core_preprocess)

if(BUILD_TESTING)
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

  add_test(NAME mid360_preprocessor_test
    COMMAND mid360_preprocessor_test
  )
  set_tests_properties(mid360_preprocessor_test PROPERTIES
    WORKING_DIRECTORY
      ${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor
  )
endif()

if(FAST_LIO_BUILD_ROS1)
  find_package(PythonLibs REQUIRED)
  find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h"
    HINTS ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  find_package(OpenMP QUIET)
  find_package(Threads REQUIRED)
  find_package(catkin REQUIRED COMPONENTS
    geometry_msgs
    nav_msgs
    sensor_msgs
    roscpp
    rospy
    std_msgs
    pcl_ros
    tf
    livox_ros_driver
    message_generation
    eigen_conversions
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

  if(BUILD_TESTING)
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

    add_test(NAME mid360_message_adapter_test
      COMMAND mid360_message_adapter_test
    )
    set_tests_properties(mid360_message_adapter_test PROPERTIES
      WORKING_DIRECTORY
        ${CMAKE_CURRENT_SOURCE_DIR}/test/data/mid360_preprocessor
    )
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
    ROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/"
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
    ${catkin_LIBRARIES}
    ${PCL_LIBRARIES}
    ${PYTHON_LIBRARIES}
    Threads::Threads
  )
  if(OpenMP_CXX_FOUND)
    target_link_libraries(fastlio_mapping PRIVATE OpenMP::OpenMP_CXX)
  endif()
  fast_lio_enable_sanitizers(fastlio_mapping)
endif()
