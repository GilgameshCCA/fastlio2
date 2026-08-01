#ifndef FAST_LIO_ROS2_PRODUCTION_GRAPH_E2E_SUPPORT_HPP
#define FAST_LIO_ROS2_PRODUCTION_GRAPH_E2E_SUPPORT_HPP

#include <cstddef>
#include <filesystem>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "fast_lio/core/fast_lio_result.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {

/**
 * Black-box evidence returned by one installed ROS graph replay.
 *
 * The retained public-core lease is the Phase-4 oracle for the copied ROS
 * messages. The test owns all message copies and may inspect them after the
 * installed node and DDS context have stopped.
 *
 * This module never includes adapter/node source headers, calls production
 * callbacks directly, or substitutes a test algorithm for the installed node.
 */
struct InstalledGraphEvidence {
  bool graph_verified = false;
  bool parameters_verified = false;
  bool runtime_update_rejected = false;
  bool lidar_dds_loss_unknown_logged = false;
  bool imu_dds_loss_unknown_logged = false;
  bool input_rejection_logged = false;
  std::size_t odometry_count = 0;
  std::size_t transform_count = 0;
  std::size_t registered_cloud_count = 0;
  std::size_t body_cloud_count = 0;
  std::size_t effective_cloud_count = 0;
  std::size_t laser_map_count = 0;
  std::size_t path_count = 0;
  int child_exit_code = -1;
  core::FrameResultLease reference;
  nav_msgs::msg::Odometry odometry;
  geometry_msgs::msg::TransformStamped transform;
  sensor_msgs::msg::PointCloud2 registered_cloud;
  sensor_msgs::msg::PointCloud2 body_cloud;
};

// Runs one installed child node and deterministic DDS input/output replay.
InstalledGraphEvidence runInstalledProductionGraph(
    const std::filesystem::path& node_executable,
    const std::filesystem::path& config_path);

// Compares every frozen ROS output field with the public-core oracle.
void expectInstalledRunMatchesReference(
    const InstalledGraphEvidence& evidence);

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_PRODUCTION_GRAPH_E2E_SUPPORT_HPP
