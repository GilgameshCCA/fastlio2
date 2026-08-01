#ifndef FAST_LIO_ROS2_RESULT_ADAPTER_HPP
#define FAST_LIO_ROS2_RESULT_ADAPTER_HPP

#include <optional>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "fast_lio/core/fast_lio_result.hpp"

namespace fast_lio {
namespace ros2 {

/**
 * Pure public-core result to ROS 2 message value conversion.
 *
 * convertFrameResultMessages() always materializes Odometry and TF, and only
 * serializes the cloud products selected by ResultMessageSelection. For
 * example, dense registered output reads undistorted_world directly into one
 * PointCloud2 payload. The module preserves camera_init/body frames, LiDAR end
 * time, raw x/y/z/w quaternion coefficients, current covariance, and source
 * point order.
 *
 * The adapter does not publish, choose QoS, retain a result/lease/view, create
 * a PCL cloud, mutate point storage, own Path/PCD/files, or decide runtime
 * gates. Callers must keep every selected view alive for the duration of the
 * call and must not use a failed conversion value.
 */

/** Caller-owned publication gates needed by pure message conversion. */
struct ResultMessageSelection {
  bool scan_enabled = false;
  bool dense_enabled = true;
  bool body_scan_enabled = false;
};

/** All side-effect-free ROS values prepared for one retained result. */
struct FrameMessages {
  nav_msgs::msg::Odometry odometry;
  geometry_msgs::msg::TransformStamped transform;
  std::optional<sensor_msgs::msg::PointCloud2> registered_cloud;
  std::optional<sensor_msgs::msg::PointCloud2> body_cloud;
};

/** Closed validation outcomes before any external side effect. */
enum class FrameMessageConversionStatus {
  kAccepted,
  kInvalidTimestamp,
  kInvalidPointView,
  kPointCountOverflow,
};

/** One conversion status and a value present only after complete success. */
struct FrameMessageConversion {
  FrameMessageConversionStatus status =
      FrameMessageConversionStatus::kInvalidTimestamp;
  std::optional<FrameMessages> value;
};

// Converts one immutable public result into all selected ROS message values.
FrameMessageConversion convertFrameResultMessages(
    const core::FrameResult& result,
    ResultMessageSelection selection);

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RESULT_ADAPTER_HPP
