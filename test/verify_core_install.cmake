cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED FAST_LIO_SOURCE_DIR OR
   NOT DEFINED FAST_LIO_INSTALL_TEST_ROOT)
  message(FATAL_ERROR "source and install-test roots are required")
endif()

# Runs one subprocess and includes its complete output in any failure.
function(run_checked label)
  execute_process(
    COMMAND ${ARGN}
    RESULT_VARIABLE result
    OUTPUT_VARIABLE output
    ERROR_VARIABLE error
  )
  if(NOT result EQUAL 0)
    message(FATAL_ERROR
      "${label} failed (${result})\nstdout:\n${output}\nstderr:\n${error}")
  endif()
endfunction()

set(expected_headers
  core/fast_lio_config.hpp
  core/fast_lio_core.hpp
  core/fast_lio_export.hpp
  core/fast_lio_result.hpp
  core/measurement_group.hpp
  core/mid360_preprocessor.hpp
  core/sensor_data.hpp
  core/sensor_frontend.hpp
)
list(SORT expected_headers)

foreach(testing IN ITEMS ON OFF)
  string(TOLOWER "${testing}" case_name)
  set(case_root "${FAST_LIO_INSTALL_TEST_ROOT}/${case_name}")
  set(build_directory "${case_root}/producer")
  set(install_prefix "${case_root}/prefix")
  set(consumer_build "${case_root}/consumer")
  file(REMOVE_RECURSE "${case_root}")

  run_checked(
    "configure producer BUILD_TESTING=${testing}"
    "${CMAKE_COMMAND}"
    -S "${FAST_LIO_SOURCE_DIR}"
    -B "${build_directory}"
    -DBUILD_TESTING=${testing}
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_INSTALL_PREFIX=${install_prefix}
  )
  run_checked(
    "install producer BUILD_TESTING=${testing}"
    "${CMAKE_COMMAND}"
    --build "${build_directory}"
    --target install
    --parallel 2
  )
  run_checked(
    "configure external consumer BUILD_TESTING=${testing}"
    "${CMAKE_COMMAND}"
    -S "${FAST_LIO_SOURCE_DIR}/test/install_consumer"
    -B "${consumer_build}"
    -DCMAKE_BUILD_TYPE=Release
    -DCMAKE_PREFIX_PATH=${install_prefix}
  )
  run_checked(
    "build external consumer BUILD_TESTING=${testing}"
    "${CMAKE_COMMAND}"
    --build "${consumer_build}"
    --parallel 2
  )
  run_checked(
    "run external consumer BUILD_TESTING=${testing}"
    "${consumer_build}/fast_lio_install_consumer"
  )

  file(READ
    "${consumer_build}/CMakeFiles/fast_lio_install_consumer.dir/link.txt"
    consumer_link_command)
  if(NOT consumer_link_command MATCHES "libfast_lio_core.so" OR
     consumer_link_command MATCHES
       "fast_lio_core_(mapping|imu|frontend|preprocess)" OR
     consumer_link_command MATCHES "/src/core")
    message(FATAL_ERROR
      "external consumer link closure differs:\n${consumer_link_command}")
  endif()
  file(READ
    "${consumer_build}/CMakeFiles/fast_lio_install_consumer.dir/flags.make"
    consumer_compile_flags)
  foreach(forbidden_include IN ITEMS
      "-I${FAST_LIO_SOURCE_DIR}/include"
      "-I${FAST_LIO_SOURCE_DIR}/src")
    string(FIND
      "${consumer_compile_flags}" "${forbidden_include}" position)
    if(NOT position EQUAL -1)
      message(FATAL_ERROR
        "external consumer used source include: ${forbidden_include}")
    endif()
  endforeach()

  execute_process(
    COMMAND "${CMAKE_COMMAND}" -E env LC_ALL=C
      ldd "${consumer_build}/fast_lio_install_consumer"
    RESULT_VARIABLE ldd_result
    OUTPUT_VARIABLE dynamic_dependencies
    ERROR_VARIABLE ldd_error
  )
  if(NOT ldd_result EQUAL 0 OR
     dynamic_dependencies MATCHES "not found" OR
     NOT dynamic_dependencies MATCHES
       "libfast_lio_core.so => ${install_prefix}/lib/libfast_lio_core.so" OR
     NOT dynamic_dependencies MATCHES "libpcl_common" OR
     NOT dynamic_dependencies MATCHES "libpcl_filters" OR
     NOT dynamic_dependencies MATCHES "libgomp")
    message(FATAL_ERROR
      "external consumer dynamic closure differs\n"
      "stdout:\n${dynamic_dependencies}\nstderr:\n${ldd_error}")
  endif()

  file(
    GLOB_RECURSE installed_header_paths
    RELATIVE "${install_prefix}/include/fast_lio"
    "${install_prefix}/include/fast_lio/*"
  )
  set(installed_headers)
  foreach(path IN LISTS installed_header_paths)
    if(NOT IS_DIRECTORY "${install_prefix}/include/fast_lio/${path}")
      list(APPEND installed_headers "${path}")
    endif()
  endforeach()
  list(SORT installed_headers)
  if(NOT installed_headers STREQUAL expected_headers)
    message(FATAL_ERROR
      "installed public headers differ: ${installed_headers}")
  endif()

  set(package_directory
    "${install_prefix}/lib/cmake/fast_lio")
  file(READ
    "${package_directory}/fast_lioCoreTargets.cmake"
    targets)
  foreach(required_target IN ITEMS
      "add_library(fast_lio::core SHARED IMPORTED)"
      "add_library(fast_lio::core_frontend STATIC IMPORTED)"
      "add_library(fast_lio::core_preprocess STATIC IMPORTED)")
    string(FIND "${targets}" "${required_target}" position)
    if(position EQUAL -1)
      message(FATAL_ERROR "missing installed target: ${required_target}")
    endif()
  endforeach()
  foreach(forbidden_target IN ITEMS
      fast_lio_core_mapping
      fast_lio_core_imu
      fast_lio_core_frontend_testable
      FAST_LIO_MAPPING_ENGINE_TESTING)
    string(FIND "${targets}" "${forbidden_target}" position)
    if(NOT position EQUAL -1)
      message(FATAL_ERROR
        "internal target leaked into install: ${forbidden_target}")
    endif()
  endforeach()

  file(READ "${package_directory}/fast_lioConfig.cmake" package_config)
  foreach(required_abi_guard IN ITEMS
      "CMAKE_CXX_COMPILER_ID STREQUAL"
      "FAST_LIO_CONSUMER_GLIBCXX_ABI_MATCHES"
      "find_dependency(PCL"
      "EXACT COMPONENTS common")
    string(FIND "${package_config}" "${required_abi_guard}" position)
    if(position EQUAL -1)
      message(FATAL_ERROR
        "installed package lacks ABI guard: ${required_abi_guard}")
    endif()
  endforeach()
  foreach(forbidden_dependency IN ITEMS
      catkin
      livox_ros_driver
      roscpp
      geometry_msgs
      tf2)
    string(FIND "${package_config}" "${forbidden_dependency}" position)
    if(NOT position EQUAL -1)
      message(FATAL_ERROR
        "ROS dependency leaked into package config: ${forbidden_dependency}")
    endif()
  endforeach()

  file(GLOB core_libraries
    "${install_prefix}/lib/libfast_lio_core.so")
  list(LENGTH core_libraries core_library_count)
  if(NOT core_library_count EQUAL 1)
    message(FATAL_ERROR "installed shared core library is missing")
  endif()
  execute_process(
    COMMAND "${CMAKE_COMMAND}" -E env LC_ALL=C
      readelf -d "${install_prefix}/lib/libfast_lio_core.so"
    RESULT_VARIABLE readelf_result
    OUTPUT_VARIABLE core_dynamic_section
    ERROR_VARIABLE readelf_error
  )
  if(NOT readelf_result EQUAL 0 OR
     NOT core_dynamic_section MATCHES
       "Shared library: .*libpcl_common" OR
     NOT core_dynamic_section MATCHES
       "Shared library: .*libpcl_filters" OR
     NOT core_dynamic_section MATCHES
       "Shared library: .*libgomp")
    message(FATAL_ERROR
      "installed shared-core dependency closure differs\n"
      "stdout:\n${core_dynamic_section}\nstderr:\n${readelf_error}")
  endif()
  run_checked(
    "inspect shared core symbols BUILD_TESTING=${testing}"
    nm -C -D --defined-only "${install_prefix}/lib/libfast_lio_core.so"
  )
  execute_process(
    COMMAND nm -C -D --defined-only
      "${install_prefix}/lib/libfast_lio_core.so"
    OUTPUT_VARIABLE dynamic_symbols
  )
  if(dynamic_symbols MATCHES
      "(MappingEngine|SensorFrontend|KD_TREE|FastLioCore::Impl|FrameResultLease::Impl|fast_lio.*detail)")
    message(FATAL_ERROR
      "internal symbol leaked from shared core:\n${dynamic_symbols}")
  endif()
endforeach()
