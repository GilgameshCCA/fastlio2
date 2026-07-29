#ifndef FAST_LIO_CORE_SENSOR_DATA_HPP
#define FAST_LIO_CORE_SENSOR_DATA_HPP

#include <array>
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
 * - Mid360Frame::timestamp_seconds is seconds in the LiDAR source clock and
 *   points retain source order.
 * - ImuSample acceleration is metres per second squared and angular velocity
 *   is radians per second, both in the Mid-360 IMU sensor frame.
 * - ImuSample::raw_timestamp_seconds is seconds in the IMU source clock.
 *   Clock correction is kept separate by the sensor frontend.
 *
 * Example:
 *   Mid360Frame frame{stamp, {{x, y, z, reflectivity, tag, line, offset_ns}}};
 *   ImuSample imu{stamp, {ax, ay, az}, {gx, gy, gz}};
 *
 * These are value transport objects only. Adapters must not rotate or rescale
 * their values, and this module must not depend on ROS/Livox types or perform
 * clock synchronization.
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

struct ImuSample {
  // Seconds in the uncorrected IMU source clock.
  double raw_timestamp_seconds;
  // Measured x/y/z linear acceleration in m/s^2 in the IMU sensor frame.
  std::array<double, 3> linear_acceleration;
  // Measured x/y/z angular velocity in rad/s in the IMU sensor frame.
  std::array<double, 3> angular_velocity;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_DATA_HPP
