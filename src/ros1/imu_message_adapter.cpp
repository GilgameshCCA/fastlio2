#include "ros1/imu_message_adapter.hpp"

#include <cmath>

namespace fast_lio {
namespace ros1 {

// Copies only the finite IMU fields owned by the core transport value.
bool convertImuMessage(
    const sensor_msgs::Imu& message,
    core::ImuSample& sample) {
  const core::ImuSample candidate{
      message.header.stamp.toSec(),
      {
          message.linear_acceleration.x,
          message.linear_acceleration.y,
          message.linear_acceleration.z,
      },
      {
          message.angular_velocity.x,
          message.angular_velocity.y,
          message.angular_velocity.z,
      }};
  if (!std::isfinite(candidate.raw_timestamp_seconds)) {
    return false;
  }
  for (double value : candidate.specific_force_g) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  for (double value :
       candidate.angular_velocity_rad_per_second) {
    if (!std::isfinite(value)) {
      return false;
    }
  }
  sample = candidate;
  return true;
}

}  // namespace ros1
}  // namespace fast_lio
