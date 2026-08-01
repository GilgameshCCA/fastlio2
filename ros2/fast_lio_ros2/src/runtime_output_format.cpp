#include "runtime_output_internal.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>

#include <Eigen/Geometry>

namespace fast_lio {
namespace ros2 {
namespace detail {
namespace {

constexpr double kPi = 3.14159265358979323846;

// Appends one three-component state field in the legacy space layout.
void appendVector(
    std::ostream& output,
    const std::array<double, 3>& values) {
  output << values[0] << " " << values[1] << " " << values[2];
}

// Returns the row-major public rotation as one Eigen value.
Eigen::Matrix3d rotationMatrix(const std::array<double, 9>& values) {
  Eigen::Matrix3d rotation;
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      rotation(
          static_cast<Eigen::Index>(row),
          static_cast<Eigen::Index>(column)) = values[row * 3 + column];
    }
  }
  return rotation;
}

}  // namespace

// Returns legacy degree Euler angles from raw x/y/z/w coefficients.
std::array<double, 3> eulerDegrees(
    const std::array<double, 4>& quaternion) {
  const double x = quaternion[0];
  const double y = quaternion[1];
  const double z = quaternion[2];
  const double w = quaternion[3];
  const double square_x = x * x;
  const double square_y = y * y;
  const double square_z = z * z;
  const double square_w = w * w;
  const double unit = square_x + square_y + square_z + square_w;
  const double test = w * y - z * x;
  std::array<double, 3> angles{};
  if (test > 0.49999 * unit) {
    angles = {2.0 * std::atan2(x, w), kPi / 2.0, 0.0};
  } else if (test < -0.49999 * unit) {
    angles = {-2.0 * std::atan2(x, w), -kPi / 2.0, 0.0};
  } else {
    angles = {
        std::atan2(
            2.0 * x * w + 2.0 * y * z,
            -square_x - square_y + square_z + square_w),
        std::asin(2.0 * test / unit),
        std::atan2(
            2.0 * z * w + 2.0 * y * x,
            square_x - square_y - square_z + square_w)};
  }
  for (double& angle : angles) {
    angle *= 57.3;
  }
  return angles;
}

// Formats one pre/post state row in the frozen legacy field order.
std::string formatStateRow(
    double relative_time_seconds,
    const core::StateSnapshot& state,
    const std::array<double, 3>& body_euler,
    std::optional<std::size_t> point_count) {
  std::ostringstream output;
  output << std::setw(20) << relative_time_seconds << " ";
  appendVector(output, body_euler);
  output << " ";
  appendVector(output, state.position);
  output << " ";
  appendVector(
      output,
      eulerDegrees(state.extrinsic_orientation_quaternion));
  output << " ";
  appendVector(output, state.extrinsic_translation);
  output << " ";
  appendVector(output, state.velocity);
  output << " ";
  appendVector(output, state.gyroscope_bias);
  output << " ";
  appendVector(output, state.accelerometer_bias);
  output << " ";
  appendVector(output, state.gravity);
  if (point_count) {
    output << " " << *point_count;
  }
  output << "\n";
  return output.str();
}

// Formats one SO3 position/state row without retaining history.
std::string formatPositionRow(
    double relative_time_seconds,
    const core::StateSnapshot& state) {
  const Eigen::AngleAxisd angle_axis(rotationMatrix(state.rotation));
  const Eigen::Vector3d rotation_log =
      angle_axis.angle() * angle_axis.axis();
  std::ostringstream output;
  output << std::fixed << std::setprecision(6)
         << relative_time_seconds << " "
         << rotation_log.x() << " "
         << rotation_log.y() << " "
         << rotation_log.z() << " ";
  appendVector(output, state.position);
  output << " 0.000000 0.000000 0.000000 ";
  appendVector(output, state.velocity);
  output << " 0.000000 0.000000 0.000000 ";
  appendVector(output, state.gyroscope_bias);
  output << " ";
  appendVector(output, state.accelerometer_bias);
  output << " ";
  appendVector(output, state.gravity);
  output << "\r\n";
  return output.str();
}

// Returns the exact streaming timing CSV header.
std::string timingHeader() {
  return "time_stamp, total time, scan point size, incremental time, "
      "search time, delete size, delete time, tree size st, tree size end, "
      "add point size, preprocess time\n";
}

// Formats one timing CSV value row in frozen column order.
std::string formatTimingRow(const core::FrameResult& result) {
  std::ostringstream output;
  output << std::fixed << std::setprecision(8)
         << result.lidar_begin_time_seconds << ","
         << result.timings.total_seconds << ","
         << result.statistics.undistorted_point_count << ","
         << result.timings.map_incremental_seconds << ","
         << 0.0 << ","
         << result.statistics.deleted_point_count << ","
         << result.timings.map_delete_seconds << ","
         << result.statistics.map_total_point_count_before_update << ","
         << result.statistics.map_total_point_count << ","
         << result.statistics.inserted_point_count << ","
         << result.timings.preprocessing_seconds << "\n";
  return output.str();
}

}  // namespace detail
}  // namespace ros2
}  // namespace fast_lio
