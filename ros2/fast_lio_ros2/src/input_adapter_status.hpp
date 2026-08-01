#ifndef FAST_LIO_ROS2_INPUT_ADAPTER_STATUS_HPP
#define FAST_LIO_ROS2_INPUT_ADAPTER_STATUS_HPP

namespace fast_lio {
namespace ros2 {

/**
 * ROS-message conversion status contract shared by adapters and diagnostics.
 *
 * Adapters return one enum value; OutputChannel uses its ordinal as a fixed
 * counter index. For example, a non-finite LiDAR timestamp maps to
 * Mid360ConversionStatus::kNonFiniteTimestamp. This module describes only
 * conversion outcomes: it does not call the core, publish diagnostics, or
 * permit adding/reordering values without updating the fixed counter contract.
 */

/** Closed conversion result for one Driver2 LiDAR message. */
enum class Mid360ConversionStatus {
  kAccepted,
  kPointCountMismatch,
  kNonFiniteTimestamp,
  kNonFinitePointCoordinate,
};

/** Closed conversion result for one ROS 2 IMU message. */
enum class ImuConversionStatus {
  kAccepted,
  kNonFiniteTimestamp,
  kNonFiniteSpecificForce,
  kNonFiniteAngularVelocity,
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_INPUT_ADAPTER_STATUS_HPP
