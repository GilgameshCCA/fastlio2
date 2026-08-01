#ifndef FAST_LIO_ROS2_ROS_OUTPUT_PUBLISHER_HPP
#define FAST_LIO_ROS2_ROS_OUTPUT_PUBLISHER_HPP

#include <memory>
#include <optional>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "output_worker.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Narrow ROS publication contract owned by the serial output thread.
 *
 * The production factory creates exactly six application publishers and one
 * TF broadcaster with the frozen QoS. Each publish checks the node shutdown
 * latch and context before and after middleware entry and returns a typed sink
 * outcome. For example, a context-valid exception is a consumer failure while
 * an observed shutdown is a cancellation.
 *
 * This module performs no message conversion, result queuing, Path/PCD/file
 * work, logging, or retry. Callers must not publish from input/core callbacks,
 * bypass the returned outcome, or use the two advertise-only topics for data.
 */

/** Closed publication surface consumed only by ProductionOutputSink. */
class RosOutputPublisher {
 public:
  // Allows destruction through the production factory boundary.
  virtual ~RosOutputPublisher() = default;

  // Publishes one retained-result Odometry value.
  virtual SinkOutcome publishOdometry(
      const nav_msgs::msg::Odometry& message) noexcept = 0;

  // Broadcasts one retained-result dynamic transform.
  virtual SinkOutcome publishTransform(
      const geometry_msgs::msg::TransformStamped& message) noexcept = 0;

  // Publishes one selected world-frame registered cloud.
  virtual SinkOutcome publishRegisteredCloud(
      const sensor_msgs::msg::PointCloud2& message) noexcept = 0;

  // Publishes one selected IMU-body-frame registered cloud.
  virtual SinkOutcome publishBodyCloud(
      const sensor_msgs::msg::PointCloud2& message) noexcept = 0;

  // Publishes one already bounded Path value.
  virtual SinkOutcome publishPath(
      const nav_msgs::msg::Path& message) noexcept = 0;

  // Classifies the current monotonic latch/context state without publishing.
  virtual std::optional<CancellationReason>
  cancellationReason() const noexcept = 0;
};

// Creates the exact ROS graph publication surface or throws on construction.
std::shared_ptr<RosOutputPublisher> makeRosOutputPublisher(
    rclcpp::Node& node,
    std::shared_ptr<ShutdownLatch> shutdown_latch);

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_ROS_OUTPUT_PUBLISHER_HPP
