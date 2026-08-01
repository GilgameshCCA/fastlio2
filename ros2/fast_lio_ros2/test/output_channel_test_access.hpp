#ifndef FAST_LIO_ROS2_OUTPUT_CHANNEL_TEST_ACCESS_HPP
#define FAST_LIO_ROS2_OUTPUT_CHANNEL_TEST_ACCESS_HPP

#include "output_channel.hpp"

namespace fast_lio {
namespace ros2 {
namespace test {

/** Source-only access to deterministic OutputChannel contract operations. */
class OutputChannelTestAccess {
 public:
  // Counts one discontinuity disposition without adding a production source.
  static bool updateDiscontinuityDiagnostics(
      OutputChannel& channel,
      core::InputStatus status) {
    return channel.updateDiscontinuityDiagnostics(status);
  }

  // Adds one LiDAR delivery-gap observation for logging contract tests.
  static bool addLidarDeliveryGap(
      OutputChannel& channel,
      std::uint64_t count) {
    return channel.addLidarDeliveryGap(count);
  }

  // Adds one IMU delivery-gap observation for logging contract tests.
  static bool addImuDeliveryGap(
      OutputChannel& channel,
      std::uint64_t count) {
    return channel.addImuDeliveryGap(count);
  }

  // Moves one eligible result for fixed-queue tests.
  static std::optional<QueuedFrameResult> tryPopResult(
      OutputChannel& channel) {
    return channel.tryPopResult();
  }

  // Moves one globally earliest ordered source for ordering tests.
  static std::optional<OrderedChannelItem> tryPopNextOrdered(
      OutputChannel& channel) {
    return channel.tryPopNextOrdered();
  }

  // Takes one idle merged diagnostic for scheduling tests.
  static std::optional<InputDiagnosticsSnapshot> tryTakeDiagnostics(
      OutputChannel& channel) {
    return channel.tryTakeDiagnostics();
  }
};

}  // namespace test
}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_OUTPUT_CHANNEL_TEST_ACCESS_HPP
