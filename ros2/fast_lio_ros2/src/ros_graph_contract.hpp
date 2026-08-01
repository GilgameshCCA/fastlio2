#ifndef FAST_LIO_ROS2_ROS_GRAPH_CONTRACT_HPP
#define FAST_LIO_ROS2_ROS_GRAPH_CONTRACT_HPP

#include <rclcpp/qos.hpp>

namespace fast_lio {
namespace ros2 {
namespace graph_contract {

/**
 * Frozen QoS contract shared by ROS input and output entity construction.
 *
 * Each function returns a fresh value so callers may pass it directly to
 * rclcpp. Tests may inspect the same production contract because ROS graph
 * discovery does not portably expose keep-last depth on every target RMW.
 * This module owns no node, entity, callback, message, or mutable state.
 * Callers must not add per-entity QoS overrides outside this boundary.
 */

// Returns reliable, volatile, keep-last depth 4 for Livox LiDAR input.
inline rclcpp::QoS lidarInputQos() {
  return rclcpp::QoS(rclcpp::KeepLast(4)).reliable().durability_volatile();
}

// Returns reliable, volatile, keep-last depth 256 for IMU input.
inline rclcpp::QoS imuInputQos() {
  return rclcpp::QoS(rclcpp::KeepLast(256)).reliable().durability_volatile();
}

// Returns best-effort, volatile, keep-last depth 1 for all output clouds.
inline rclcpp::QoS cloudOutputQos() {
  return rclcpp::QoS(rclcpp::KeepLast(1))
      .best_effort()
      .durability_volatile();
}

// Returns reliable, volatile, keep-last depth 10 for Odometry output.
inline rclcpp::QoS odometryOutputQos() {
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
}

// Returns reliable, volatile, keep-last depth 1 for Path output.
inline rclcpp::QoS pathOutputQos() {
  return rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
}

// Returns reliable, volatile, keep-last depth 10 for dynamic TF output.
inline rclcpp::QoS transformOutputQos() {
  return rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
}

}  // namespace graph_contract
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_ROS_GRAPH_CONTRACT_HPP
