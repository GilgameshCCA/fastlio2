#ifndef FAST_LIO_CORE_SENSOR_DATA_HPP
#define FAST_LIO_CORE_SENSOR_DATA_HPP

#include <cstdint>
#include <vector>

namespace fast_lio {
namespace core {

/**
 * ROS-independent Mid-360 input data shared by adapters and the core.
 *
 * Contract:
 * - x/y/z are metres in the LiDAR sensor frame.
 * - offset_time is nanoseconds from the frame timestamp.
 * - reflectivity, tag, and line preserve the Livox wire values; line is a
 *   zero-based scan-line index.
 * - Mid360Frame::timestamp_seconds is seconds in the source clock and points
 *   retain source order.
 *
 * Example:
 *   Mid360Frame frame{stamp, {{x, y, z, reflectivity, tag, line, offset_ns}}};
 *
 * These are transport data objects only. Core code must not add ROS/Livox
 * message types or infer clock synchronization through this module.
 */
struct Mid360Point {
  // Cartesian position in metres in the LiDAR sensor frame.
  float x;
  float y;
  float z;
  // Raw Livox reflectivity, return tag, and zero-based scan-line values.
  std::uint8_t reflectivity;
  std::uint8_t tag;
  std::uint8_t line;
  // Nanoseconds elapsed since Mid360Frame::timestamp_seconds.
  std::uint32_t offset_time;
};

struct Mid360Frame {
  // Frame timestamp in seconds in the adapter's source clock.
  double timestamp_seconds;
  // Source-ordered points belonging to this frame.
  std::vector<Mid360Point> points;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_DATA_HPP
