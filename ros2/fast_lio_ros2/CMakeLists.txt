cmake_minimum_required(VERSION 3.16)
project(fast_lio_ros2 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Threads REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(fast_lio CONFIG REQUIRED)

get_filename_component(
  FAST_LIO_REPOSITORY_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." REALPATH)
get_filename_component(
  FAST_LIO_CORE_INSTALL_PREFIX "${fast_lio_DIR}/../../.." REALPATH)
string(FIND
  "${FAST_LIO_CORE_INSTALL_PREFIX}/"
  "${FAST_LIO_REPOSITORY_ROOT}/"
  FAST_LIO_CORE_PREFIX_IN_SOURCE)
if(FAST_LIO_CORE_PREFIX_IN_SOURCE EQUAL 0)
  message(FATAL_ERROR "fast_lio must be consumed from an external install prefix")
endif()

get_target_property(
  FAST_LIO_CORE_PUBLIC_INCLUDES fast_lio::core INTERFACE_INCLUDE_DIRECTORIES)
foreach(FAST_LIO_CORE_INCLUDE IN LISTS FAST_LIO_CORE_PUBLIC_INCLUDES)
  string(FIND
    "${FAST_LIO_CORE_INCLUDE}/"
    "${FAST_LIO_REPOSITORY_ROOT}/"
    FAST_LIO_CORE_INCLUDE_IN_SOURCE)
  if(FAST_LIO_CORE_INCLUDE_IN_SOURCE EQUAL 0)
    message(FATAL_ERROR "fast_lio::core exposes a source-tree include")
  endif()
endforeach()

add_library(fast_lio_ros2_node STATIC
  src/fast_lio_node.cpp
  src/parameter_config.cpp
)
ament_target_dependencies(
  fast_lio_ros2_node builtin_interfaces rclcpp livox_ros_driver2 sensor_msgs)
target_link_libraries(fast_lio_ros2_node fast_lio::core)
target_include_directories(fast_lio_ros2_node PUBLIC src)

add_library(fast_lio_ros2_input_adapters STATIC
  src/imu_message_adapter.cpp
  src/mid360_message_adapter.cpp
)
ament_target_dependencies(
  fast_lio_ros2_input_adapters builtin_interfaces livox_ros_driver2 sensor_msgs)
target_link_libraries(fast_lio_ros2_input_adapters fast_lio::core)
target_include_directories(fast_lio_ros2_input_adapters PUBLIC src)

add_library(fast_lio_ros2_output_channel STATIC
  src/input_diagnostics.cpp
  src/output_channel.cpp
  src/output_worker.cpp
  src/output_worker_consumption.cpp
)
target_link_libraries(
  fast_lio_ros2_output_channel fast_lio::core Threads::Threads)
target_include_directories(fast_lio_ros2_output_channel PUBLIC src)

add_library(fast_lio_ros2_result_adapter STATIC
  src/result_adapter.cpp
)
ament_target_dependencies(
  fast_lio_ros2_result_adapter
  builtin_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs)
target_link_libraries(fast_lio_ros2_result_adapter fast_lio::core)
target_include_directories(fast_lio_ros2_result_adapter PUBLIC src)

add_library(fast_lio_ros2_runtime_output STATIC
  src/runtime_output.cpp
  src/runtime_output_files.cpp
  src/runtime_output_format.cpp
  src/runtime_output_pcd.cpp
)
ament_target_dependencies(
  fast_lio_ros2_runtime_output builtin_interfaces geometry_msgs nav_msgs)
target_link_libraries(
  fast_lio_ros2_runtime_output
  fast_lio_ros2_result_adapter
  fast_lio::core)
target_include_directories(fast_lio_ros2_runtime_output PUBLIC src)

add_library(fast_lio_ros2_runtime_logger STATIC
  src/rclcpp_runtime_log_sink.cpp
  src/runtime_logger.cpp
  src/runtime_logger_diagnostics.cpp
  src/runtime_logger_events.cpp
)
ament_target_dependencies(fast_lio_ros2_runtime_logger rclcpp)
target_link_libraries(
  fast_lio_ros2_runtime_logger
  fast_lio_ros2_output_channel
  fast_lio_ros2_runtime_output)
target_include_directories(fast_lio_ros2_runtime_logger PUBLIC src)

add_library(fast_lio_ros2_ros_output STATIC
  src/production_output_sink.cpp
  src/ros_output_publisher.cpp
)
ament_target_dependencies(
  fast_lio_ros2_ros_output
  geometry_msgs
  nav_msgs
  rclcpp
  sensor_msgs
  tf2_ros)
target_link_libraries(
  fast_lio_ros2_ros_output
  fast_lio_ros2_output_channel
  fast_lio_ros2_result_adapter
  fast_lio_ros2_runtime_logger
  fast_lio_ros2_runtime_output)
target_include_directories(fast_lio_ros2_ros_output PUBLIC src)

target_link_libraries(
  fast_lio_ros2_node
  fast_lio_ros2_input_adapters
  fast_lio_ros2_ros_output)

add_executable(fastlio_mapping
  src/main.cpp
)
ament_target_dependencies(fastlio_mapping rclcpp)
target_link_libraries(fastlio_mapping fast_lio_ros2_node)
set_target_properties(fastlio_mapping PROPERTIES
  INSTALL_RPATH_USE_LINK_PATH TRUE
)

install(TARGETS fastlio_mapping
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)
install(FILES "${FAST_LIO_REPOSITORY_ROOT}/LICENSE"
  DESTINATION share/${PROJECT_NAME}
)

include(CTest)
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_package(rcl_interfaces REQUIRED)
  find_package(tf2_msgs REQUIRED)
  ament_add_gtest(fast_lio_ros2_parameter_config_test
    test/parameter_config_test.cpp
  )
  target_link_libraries(
    fast_lio_ros2_parameter_config_test fast_lio_ros2_node)
  target_include_directories(
    fast_lio_ros2_parameter_config_test PRIVATE src)
  target_compile_definitions(
    fast_lio_ros2_parameter_config_test PRIVATE
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/config/mid360.yaml\""
  )
  set_tests_properties(fast_lio_ros2_parameter_config_test PROPERTIES
    LABELS "phase5;parameters"
  )
  ament_add_gtest(fast_lio_ros2_input_adapter_test
    test/input_adapter_test.cpp
  )
  ament_target_dependencies(
    fast_lio_ros2_input_adapter_test livox_ros_driver2 sensor_msgs)
  target_link_libraries(
    fast_lio_ros2_input_adapter_test fast_lio_ros2_input_adapters)
  target_include_directories(
    fast_lio_ros2_input_adapter_test PRIVATE src)
  set_tests_properties(fast_lio_ros2_input_adapter_test PROPERTIES
    LABELS "phase5;input_adapters"
  )
  ament_add_gtest(fast_lio_ros2_node_lifecycle_test
    test/node_lifecycle_test.cpp
    test/node_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_node_lifecycle_test fast_lio_ros2_node)
  target_include_directories(
    fast_lio_ros2_node_lifecycle_test PRIVATE src)
  target_compile_definitions(
    fast_lio_ros2_node_lifecycle_test PRIVATE
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/config/mid360.yaml\""
  )
  set_tests_properties(fast_lio_ros2_node_lifecycle_test PROPERTIES
    LABELS "phase5;node_lifecycle"
  )
  add_executable(fast_lio_ros2_fault_exit_process
    test/fault_exit_process.cpp
    test/node_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_fault_exit_process fast_lio_ros2_node)
  target_include_directories(
    fast_lio_ros2_fault_exit_process PRIVATE src test)
  target_compile_definitions(
    fast_lio_ros2_fault_exit_process PRIVATE
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/config/mid360.yaml\""
  )
  add_test(
    NAME fast_lio_ros2_fault_exit_process
    COMMAND $<TARGET_FILE:fast_lio_ros2_fault_exit_process>
  )
  set_tests_properties(fast_lio_ros2_fault_exit_process PROPERTIES
    LABELS "phase5;node_lifecycle;adapter_fault;process"
    ENVIRONMENT "ROS_DOMAIN_ID=146"
    TIMEOUT 20
    WILL_FAIL TRUE
  )
  ament_add_gtest(fast_lio_ros2_production_node_test
    test/production_node_test.cpp
    test/node_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_production_node_test fast_lio_ros2_node)
  target_include_directories(
    fast_lio_ros2_production_node_test PRIVATE src test)
  target_compile_definitions(
    fast_lio_ros2_production_node_test PRIVATE
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/config/mid360.yaml\""
  )
  set_tests_properties(fast_lio_ros2_production_node_test PROPERTIES
    LABELS "phase5;production_node;assembly"
    ENVIRONMENT "ROS_DOMAIN_ID=147"
  )
  ament_add_gtest(fast_lio_ros2_production_graph_e2e_test
    test/production_graph_e2e_assertions.cpp
    test/production_graph_e2e_process.cpp
    test/production_graph_e2e_test.cpp
    test/production_graph_e2e_support.cpp
  )
  ament_target_dependencies(
    fast_lio_ros2_production_graph_e2e_test
    builtin_interfaces
    geometry_msgs
    livox_ros_driver2
    nav_msgs
    rcl_interfaces
    rclcpp
    sensor_msgs
    tf2_msgs)
  target_link_libraries(
    fast_lio_ros2_production_graph_e2e_test fast_lio::core)
  target_include_directories(
    fast_lio_ros2_production_graph_e2e_test PRIVATE test)
  target_compile_definitions(
    fast_lio_ros2_production_graph_e2e_test PRIVATE
    "FAST_LIO_ROS2_TEST_NODE_EXECUTABLE=\"${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/fastlio_mapping\""
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/mid360.yaml\""
  )
  add_dependencies(
    fast_lio_ros2_production_graph_e2e_test fastlio_mapping)
  set_tests_properties(
    fast_lio_ros2_production_graph_e2e_test PROPERTIES
    LABELS "phase5;production_node;ros_graph;e2e;installed;cyclonedds"
    ENVIRONMENT
      "ROS_DOMAIN_ID=148;RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"
  )
  add_test(
    NAME fast_lio_ros2_production_graph_e2e_fastrtps
    COMMAND $<TARGET_FILE:fast_lio_ros2_production_graph_e2e_test>
  )
  set_tests_properties(
    fast_lio_ros2_production_graph_e2e_fastrtps PROPERTIES
    LABELS "phase5;production_node;ros_graph;e2e;installed;fastrtps"
    ENVIRONMENT
      "ROS_DOMAIN_ID=149;RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
  )
  ament_add_gtest(fast_lio_ros2_ros_output_publisher_test
    test/ros_output_publisher_test.cpp
  )
  target_link_libraries(
    fast_lio_ros2_ros_output_publisher_test fast_lio_ros2_ros_output)
  target_include_directories(
    fast_lio_ros2_ros_output_publisher_test PRIVATE src)
  set_tests_properties(
    fast_lio_ros2_ros_output_publisher_test PROPERTIES
    LABELS "phase5;ros_output;publish_failure;cancellation"
  )
  ament_add_gtest(fast_lio_ros2_result_queue_test
    test/result_queue_test.cpp
  )
  target_link_libraries(
    fast_lio_ros2_result_queue_test fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_result_queue_test PRIVATE src)
  set_tests_properties(fast_lio_ros2_result_queue_test PROPERTIES
    LABELS "phase5;output_channel;result_queue"
  )
  ament_add_gtest(fast_lio_ros2_event_queue_test
    test/event_queue_test.cpp
  )
  target_link_libraries(
    fast_lio_ros2_event_queue_test fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_event_queue_test PRIVATE src)
  set_tests_properties(fast_lio_ros2_event_queue_test PROPERTIES
    LABELS "phase5;output_channel;event_queue;adapter_fault"
  )
  ament_add_gtest(fast_lio_ros2_output_channel_diagnostics_test
    test/output_channel_diagnostics_test.cpp
  )
  target_link_libraries(
    fast_lio_ros2_output_channel_diagnostics_test
    fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_output_channel_diagnostics_test PRIVATE src)
  set_tests_properties(
    fast_lio_ros2_output_channel_diagnostics_test PROPERTIES
    LABELS "phase5;output_channel;input_diagnostics;scheduling"
  )
  ament_add_gtest(fast_lio_ros2_output_worker_test
    test/output_worker_test.cpp
    test/output_worker_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_output_worker_test fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_output_worker_test PRIVATE src)
  set_tests_properties(fast_lio_ros2_output_worker_test PROPERTIES
    LABELS "phase5;output_worker;shutdown;consumer_fault"
  )
  ament_add_gtest(fast_lio_ros2_output_worker_fault_test
    test/output_worker_fault_test.cpp
    test/output_worker_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_output_worker_fault_test fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_output_worker_fault_test PRIVATE src test)
  set_tests_properties(fast_lio_ros2_output_worker_fault_test PROPERTIES
    LABELS "phase5;output_worker;consumer_fault;fault_ordering"
  )
  ament_add_gtest(fast_lio_ros2_output_channel_long_run_test
    test/output_channel_long_run_test.cpp
    test/output_channel_long_run_test_support.cpp
    test/output_worker_test_support.cpp
  )
  ament_target_dependencies(
    fast_lio_ros2_output_channel_long_run_test rclcpp)
  target_link_libraries(
    fast_lio_ros2_output_channel_long_run_test
    fast_lio_ros2_node
    fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_output_channel_long_run_test PRIVATE src test)
  target_compile_definitions(
    fast_lio_ros2_output_channel_long_run_test PRIVATE
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/config/mid360.yaml\""
  )
  set_tests_properties(
    fast_lio_ros2_output_channel_long_run_test PROPERTIES
    LABELS "phase5;output_channel;long_run;capacity"
  )
  add_executable(phase6_ros2_memory_envelope_driver
    test/phase6_memory_envelope_driver.cpp
  )
  ament_target_dependencies(
    phase6_ros2_memory_envelope_driver
    builtin_interfaces
    livox_ros_driver2
    nav_msgs
    rclcpp
    sensor_msgs)
  add_dependencies(
    phase6_ros2_memory_envelope_driver fastlio_mapping)

  add_executable(phase6_ros2_map_capacity_fault_process
    test/phase6_map_capacity_fault_process.cpp
    test/node_test_support.cpp
  )
  target_link_libraries(
    phase6_ros2_map_capacity_fault_process fast_lio_ros2_node)
  target_include_directories(
    phase6_ros2_map_capacity_fault_process PRIVATE src test)
  target_compile_definitions(
    phase6_ros2_map_capacity_fault_process PRIVATE
    "FAST_LIO_ROS2_TEST_CONFIG_PATH=\"${CMAKE_CURRENT_SOURCE_DIR}/config/mid360.yaml\""
  )

  add_executable(phase6_mid360_core_oracle
    test/phase6_mid360_core_oracle.cpp
  )
  ament_target_dependencies(
    phase6_mid360_core_oracle
    livox_ros_driver2
    rclcpp
    sensor_msgs)
  target_link_libraries(
    phase6_mid360_core_oracle
    fast_lio_ros2_input_adapters
    fast_lio_ros2_node)
  target_include_directories(
    phase6_mid360_core_oracle PRIVATE src)

  add_executable(phase6_mid360_output_observer
    test/phase6_mid360_output_observer.cpp
  )
  ament_target_dependencies(
    phase6_mid360_output_observer
    nav_msgs
    rclcpp
    sensor_msgs)

  add_custom_target(phase6_ros2_mid360_memory_test
    COMMAND
      "${CMAKE_COMMAND}" -E env "PYTHONDONTWRITEBYTECODE=1"
      "${Python3_EXECUTABLE}"
      -B
      "${CMAKE_CURRENT_SOURCE_DIR}/test/phase6_mid360_replay_test.py"
      --node
      "${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/fastlio_mapping"
      --config
      "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/mid360.yaml"
      --oracle "$<TARGET_FILE:phase6_mid360_core_oracle>"
      --observer "$<TARGET_FILE:phase6_mid360_output_observer>"
      --monitor
      "${FAST_LIO_REPOSITORY_ROOT}/test/monitor_process_memory.py"
      --bag-root "${FAST_LIO_REPOSITORY_ROOT}/mid360"
      --manifest
      "${FAST_LIO_REPOSITORY_ROOT}/test/data/phase6_memory/mid360_content_manifest.tsv"
      --output-root
      "${CMAKE_CURRENT_BINARY_DIR}/phase6_mid360_acceptance"
    DEPENDS
      fastlio_mapping
      phase6_mid360_core_oracle
      phase6_mid360_output_observer
    USES_TERMINAL
  )
  if(CMAKE_BUILD_TYPE STREQUAL "Release")
    foreach(FAST_LIO_PHASE6_RMW IN ITEMS
        rmw_cyclonedds_cpp
        rmw_fastrtps_cpp)
      if(FAST_LIO_PHASE6_RMW STREQUAL "rmw_cyclonedds_cpp")
        set(FAST_LIO_PHASE6_DOMAIN_ID 150)
        set(FAST_LIO_PHASE6_RMW_LABEL cyclonedds)
      else()
        set(FAST_LIO_PHASE6_DOMAIN_ID 160)
        set(FAST_LIO_PHASE6_RMW_LABEL fastrtps)
      endif()
      add_test(
        NAME phase6_ros2_memory_envelope_${FAST_LIO_PHASE6_RMW_LABEL}
        COMMAND
          "${CMAKE_COMMAND}" -E env "PYTHONDONTWRITEBYTECODE=1"
          "${Python3_EXECUTABLE}"
          -B
          "${CMAKE_CURRENT_SOURCE_DIR}/test/phase6_memory_envelope_test.py"
          --node
          "${CMAKE_INSTALL_PREFIX}/lib/${PROJECT_NAME}/fastlio_mapping"
          --config
          "${CMAKE_INSTALL_PREFIX}/share/${PROJECT_NAME}/config/mid360.yaml"
          --driver
          "$<TARGET_FILE:phase6_ros2_memory_envelope_driver>"
          --fault-process
          "$<TARGET_FILE:phase6_ros2_map_capacity_fault_process>"
          --monitor
          "${FAST_LIO_REPOSITORY_ROOT}/test/monitor_process_memory.py"
          --output-root
          "${CMAKE_CURRENT_BINARY_DIR}/phase6_memory_${FAST_LIO_PHASE6_RMW_LABEL}"
          --rmw "${FAST_LIO_PHASE6_RMW}"
      )
      set_tests_properties(
        phase6_ros2_memory_envelope_${FAST_LIO_PHASE6_RMW_LABEL}
        PROPERTIES
        LABELS
          "phase6;installed;memory;${FAST_LIO_PHASE6_RMW_LABEL}"
        ENVIRONMENT
          "ROS_DOMAIN_ID=${FAST_LIO_PHASE6_DOMAIN_ID};RMW_IMPLEMENTATION=${FAST_LIO_PHASE6_RMW}"
        RUN_SERIAL TRUE
        TIMEOUT 4800)
    endforeach()
  endif()
  ament_add_gtest(fast_lio_ros2_result_message_adapter_test
    test/result_message_adapter_test.cpp
  )
  target_link_libraries(
    fast_lio_ros2_result_message_adapter_test fast_lio_ros2_result_adapter)
  target_include_directories(
    fast_lio_ros2_result_message_adapter_test PRIVATE src)
  set_tests_properties(
    fast_lio_ros2_result_message_adapter_test PROPERTIES
    LABELS "phase5;result_adapter;messages"
  )
  ament_add_gtest(fast_lio_ros2_runtime_output_test
    test/runtime_output_path_test.cpp
    test/runtime_output_pcd_test.cpp
    test/runtime_output_stream_test.cpp
    test/runtime_output_worker_fault_test.cpp
    test/runtime_output_test_support.cpp
    test/output_worker_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_runtime_output_test
    fast_lio_ros2_runtime_output
    fast_lio_ros2_output_channel)
  target_include_directories(
    fast_lio_ros2_runtime_output_test PRIVATE src test)
  set_tests_properties(
    fast_lio_ros2_runtime_output_test PROPERTIES
    LABELS "phase5;runtime_output;path;pcd;streaming_files"
  )
  ament_add_gtest(fast_lio_ros2_runtime_logger_test
    test/runtime_logger_test.cpp
    test/runtime_logger_test_support.cpp
    test/output_worker_test_support.cpp
  )
  target_link_libraries(
    fast_lio_ros2_runtime_logger_test fast_lio_ros2_runtime_logger)
  target_include_directories(
    fast_lio_ros2_runtime_logger_test PRIVATE src test)
  set_tests_properties(
    fast_lio_ros2_runtime_logger_test PROPERTIES
    LABELS "phase5;runtime_logger;logging_manifest"
  )
  add_test(
    NAME fast_lio_ros2_logging_contract
    COMMAND
      "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/verify_logging_contract.py"
      --manifest
      "${FAST_LIO_REPOSITORY_ROOT}/test/data/ros2_adapter/logging_manifest.json"
      --logger-source
      "${CMAKE_CURRENT_SOURCE_DIR}/src/runtime_logger.cpp"
      --output-channel
      "${CMAKE_CURRENT_SOURCE_DIR}/src/output_channel.cpp"
      --node
      "${CMAKE_CURRENT_SOURCE_DIR}/src/fast_lio_node.cpp"
  )
  set_tests_properties(fast_lio_ros2_logging_contract PROPERTIES
    LABELS "phase5;runtime_logger;logging_manifest;callback_boundary"
  )
  add_test(
    NAME fast_lio_ros2_resources
    COMMAND
      "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/verify_resources.py"
      --repository "${FAST_LIO_REPOSITORY_ROOT}"
      --source "${CMAKE_CURRENT_SOURCE_DIR}"
      --install-prefix "${CMAKE_INSTALL_PREFIX}"
  )
  set_tests_properties(fast_lio_ros2_resources PROPERTIES
    LABELS "phase5;resources;config;launch;rviz;install"
    ENVIRONMENT
      "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}:$ENV{AMENT_PREFIX_PATH}"
  )
  add_test(
    NAME fast_lio_ros2_installed_launch
    COMMAND
      "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/verify_installed_launch.py"
      --install-prefix "${CMAKE_INSTALL_PREFIX}"
  )
  set_tests_properties(fast_lio_ros2_installed_launch PROPERTIES
    LABELS "phase5;resources;launch;install;lifecycle"
    ENVIRONMENT
      "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}:$ENV{AMENT_PREFIX_PATH}"
  )
  add_test(
    NAME fast_lio_ros2_package_boundary
    COMMAND
      "${Python3_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/verify_package_boundary.py"
      --build-directory "${CMAKE_CURRENT_BINARY_DIR}"
      --install-prefix "${CMAKE_INSTALL_PREFIX}"
      --repository-root "${FAST_LIO_REPOSITORY_ROOT}"
      --core-prefix "${FAST_LIO_CORE_INSTALL_PREFIX}"
      --package-source "${CMAKE_CURRENT_SOURCE_DIR}"
  )
  set_tests_properties(fast_lio_ros2_package_boundary PROPERTIES
    LABELS "phase5;package_boundary"
  )
endif()

ament_package()
