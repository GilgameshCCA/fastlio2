#ifndef FAST_LIO_ROS2_PARAMETER_CONFIG_HPP
#define FAST_LIO_ROS2_PARAMETER_CONFIG_HPP

#include <array>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/parameter.hpp>

#include "fast_lio/core/fast_lio_config.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Fixed ROS 2 parameter-to-adapter configuration boundary.
 *
 * Contract:
 * - declareAndReadAdapterConfig declares exactly the 32 frozen identity names
 *   once, applies ROS 2 native INTEGER/DOUBLE checks, and returns owned values.
 * - The returned core config contains only algorithm/input/output-selection
 *   values; ROS topic, publication, and file policy remain in adapter structs.
 * - Path, PCD, caller queue, and later output-channel capacities are constants,
 *   not ROS parameters. All runtime parameter writes are rejected.
 *
 * Example:
 *   AdapterConfig config = declareAndReadAdapterConfig(node);
 *   core::FastLioCore core(config.core);
 *
 * This module does not start the core, create middleware entities, access
 * output-channel state, write files, or implement a generic parameter system.
 * Other modules must consume AdapterConfig fields instead of reading the node
 * parameter service again.
 */

/** Publication switches owned by the ROS 2 result consumer. */
struct PublicationConfig {
  bool path_enabled = true;
  bool scan_enabled = true;
  bool dense_enabled = true;
  bool body_scan_enabled = true;
};

/** File policy owned by the runtime-output module. */
struct RuntimeOutputConfig {
  std::string output_directory;
  bool position_log_enabled = false;
  bool pcd_enabled = false;
  int pcd_interval = 50;
};

/** Complete single-read adapter configuration assembled at node construction. */
struct AdapterConfig {
  core::FastLioCoreConfig core;
  PublicationConfig publication;
  RuntimeOutputConfig runtime;
  std::string lidar_topic;
  std::string imu_topic;
};

/** Typed construction failure for the one intentionally incompatible value. */
class PcdIntervalOutOfRange final : public std::invalid_argument {
 public:
  // Retains the precise bounded-policy explanation for the caller.
  explicit PcdIntervalOutOfRange(const std::string& message);
};

// Returns the exact ordered identity parameter-name contract.
const std::array<std::string_view, 32>& adapterParameterNames();

// Declares and reads the frozen parameters into one owned configuration value.
AdapterConfig declareAndReadAdapterConfig(rclcpp::Node& node);

// Rejects every post-construction algorithm or output parameter write.
rcl_interfaces::msg::SetParametersResult rejectRuntimeParameterChanges(
    const std::vector<rclcpp::Parameter>& parameters);

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_PARAMETER_CONFIG_HPP
