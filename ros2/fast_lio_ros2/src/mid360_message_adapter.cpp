#include "mid360_message_adapter.hpp"

#include <cmath>
#include <cstddef>
#include <utility>

namespace fast_lio {
namespace ros2 {
namespace {

// Converts the integer ROS source stamp to seconds without clock correction.
double sourceTimestampSeconds(const builtin_interfaces::msg::Time& stamp) {
  constexpr double kNanosecondsToSeconds = 1.0e-9;
  return static_cast<double>(stamp.sec) +
      static_cast<double>(stamp.nanosec) * kNanosecondsToSeconds;
}

}  // namespace

// Converts one complete Driver2 message and commits only on success.
Mid360ConversionStatus convertMid360Message(
    const livox_ros_driver2::msg::CustomMsg& message,
    core::Mid360Frame& frame) {
  if (static_cast<std::size_t>(message.point_num) != message.points.size()) {
    return Mid360ConversionStatus::kPointCountMismatch;
  }

  core::Mid360Frame candidate;
  candidate.timestamp_seconds = sourceTimestampSeconds(message.header.stamp);
  if (!std::isfinite(candidate.timestamp_seconds)) {
    return Mid360ConversionStatus::kNonFiniteTimestamp;
  }

  candidate.points.reserve(message.points.size());
  for (const auto& point : message.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) ||
        !std::isfinite(point.z)) {
      return Mid360ConversionStatus::kNonFinitePointCoordinate;
    }
    candidate.points.push_back(core::Mid360Point{
        point.x,
        point.y,
        point.z,
        point.reflectivity,
        point.tag,
        point.line,
        point.offset_time});
  }

  frame = std::move(candidate);
  return Mid360ConversionStatus::kAccepted;
}

}  // namespace ros2
}  // namespace fast_lio
