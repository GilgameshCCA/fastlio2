#include "imu_message_adapter.hpp"

#include <algorithm>
#include <cmath>

namespace fast_lio {
namespace ros2 {
namespace {

// Converts the integer ROS source stamp to seconds without clock correction.
double sourceTimestampSeconds(const builtin_interfaces::msg::Time& stamp) {
  constexpr double kNanosecondsToSeconds = 1.0e-9;
  return static_cast<double>(stamp.sec) +
      static_cast<double>(stamp.nanosec) * kNanosecondsToSeconds;
}

// Reports whether every copied component of one fixed array is finite.
bool valuesAreFinite(const std::array<double, 3>& values) {
  return std::all_of(
      values.begin(), values.end(),
      [](double value) { return std::isfinite(value); });
}

}  // namespace

// Converts one IMU message and commits the core value only on success.
ImuConversionStatus convertImuMessage(
    const sensor_msgs::msg::Imu& message,
    core::ImuSample& sample) {
  const core::ImuSample candidate{
      sourceTimestampSeconds(message.header.stamp),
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
    return ImuConversionStatus::kNonFiniteTimestamp;
  }
  if (!valuesAreFinite(candidate.specific_force_g)) {
    return ImuConversionStatus::kNonFiniteSpecificForce;
  }
  if (!valuesAreFinite(candidate.angular_velocity_rad_per_second)) {
    return ImuConversionStatus::kNonFiniteAngularVelocity;
  }

  sample = candidate;
  return ImuConversionStatus::kAccepted;
}

}  // namespace ros2
}  // namespace fast_lio
