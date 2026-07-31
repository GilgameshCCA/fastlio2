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
 * - ImuSample specific force retains the native Mid-360 unit `g`; angular
 *   velocity is radians per second. Both use the Mid-360 IMU sensor frame.
 * - ImuSample::raw_timestamp_seconds is seconds in the IMU source clock.
 *   Clock correction is kept separate by the sensor frontend.
 *
 * Example:
 *   Mid360Frame frame{stamp, {{x, y, z, reflectivity, tag, line, offset_ns}}};
 *   ImuSample imu{stamp, {ax, ay, az}, {gx, gy, gz}};
 *
 * These are value transport objects only. Adapters must not rotate, rescale,
 * infer, or convert their values. Callers must provide native `g`, not SI
 * acceleration. This module must not depend on ROS/Livox types or perform
 * clock synchronization.
 */

/**
 * One source-ordered Mid-360 point in the LiDAR sensor frame.
 *
 * This value preserves Livox wire fields. It performs no feature extraction,
 * coordinate transform, timestamp correction, or capacity management.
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

/**
 * One complete Mid-360 frame owned by the receiver after a successful push.
 *
 * The vector preserves source order. A frame carries no IMU, corrected clock,
 * preprocessing result, or mutable reference to frontend storage.
 */
struct Mid360Frame {
  // Frame timestamp in seconds in the adapter's source clock.
  double timestamp_seconds;
  // Source-ordered points belonging to this frame.
  std::vector<Mid360Point> points;
};

/**
 * One Mid-360 native IMU sample copied by value at the public input boundary.
 *
 * `specific_force_g` is the unscaled Driver2/Mid-360 value in `g`;
 * `angular_velocity_rad_per_second` is in `rad/s`. Both arrays use source IMU
 * axes. Non-Driver2 callers must provide these exact units and must not use
 * this type for SI acceleration without converting it to `g` first.
 */
struct ImuSample {
  // Seconds in the uncorrected IMU source clock.
  double raw_timestamp_seconds;
  // Measured x/y/z native specific force in g in the IMU sensor frame.
  std::array<double, 3> specific_force_g;
  // Measured x/y/z angular velocity in rad/s in the IMU sensor frame.
  std::array<double, 3> angular_velocity_rad_per_second;
};

}  // namespace core
}  // namespace fast_lio

#endif  // FAST_LIO_CORE_SENSOR_DATA_HPP
