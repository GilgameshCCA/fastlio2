#ifndef FAST_LIO_ROS2_RCLCPP_RUNTIME_LOG_SINK_HPP
#define FAST_LIO_ROS2_RCLCPP_RUNTIME_LOG_SINK_HPP

#include <rclcpp/logger.hpp>

#include "runtime_logger.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Production adapter from bounded runtime records to one rclcpp logger.
 *
 * emit() renders a stable reason token plus numeric context at the descriptor's
 * frozen level. The object owns only a cheap rclcpp::Logger value and is called
 * serially by construction code or the output thread. It must not be called
 * from input/core callbacks or used to recover from its own failure.
 */
class RclcppRuntimeLogSink final : public RuntimeLogSink {
 public:
  // Copies the node logger handle used by all later serial emissions.
  explicit RclcppRuntimeLogSink(rclcpp::Logger logger) noexcept;

  // Renders one bounded record at its manifest-defined severity.
  bool emit(const RuntimeLogRecord& record) noexcept override;

 private:
  rclcpp::Logger logger_;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RCLCPP_RUNTIME_LOG_SINK_HPP
