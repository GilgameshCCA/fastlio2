#include "runtime_output_internal.hpp"

#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <optional>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>

namespace fast_lio {
namespace ros2 {
namespace detail {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::size_t kNumberBufferSize = 512U;
constexpr std::size_t kStateRowCapacity = 768U;
constexpr std::size_t kPositionRowCapacity = 8192U;
constexpr std::size_t kTimingRowCapacity = 4096U;

// Appends one floating-point value with the requested legacy precision.
void appendDouble(
    std::string& output,
    double value,
    std::chars_format format,
    int precision,
    std::size_t width = 0U) {
  std::array<char, kNumberBufferSize> buffer{};
  const auto converted = std::to_chars(
      buffer.data(),
      buffer.data() + buffer.size(),
      value,
      format,
      precision);
  if (converted.ec != std::errc{}) {
    throw std::runtime_error("failed to format runtime output value");
  }
  const std::size_t size = static_cast<std::size_t>(
      converted.ptr - buffer.data());
  if (size < width) {
    output.append(width - size, ' ');
  }
  output.append(buffer.data(), size);
}

// Appends one unsigned integer without allocating a temporary string.
void appendSize(std::string& output, std::size_t value) {
  std::array<char, 32> buffer{};
  const auto converted = std::to_chars(
      buffer.data(), buffer.data() + buffer.size(), value);
  if (converted.ec != std::errc{}) {
    throw std::runtime_error("failed to format runtime output count");
  }
  output.append(
      buffer.data(),
      static_cast<std::size_t>(converted.ptr - buffer.data()));
}

// Appends one three-component state field in the legacy space layout.
void appendVector(
    std::string& output,
    const std::array<double, 3>& values,
    std::chars_format format,
    int precision) {
  appendDouble(output, values[0], format, precision);
  output.push_back(' ');
  appendDouble(output, values[1], format, precision);
  output.push_back(' ');
  appendDouble(output, values[2], format, precision);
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
void formatStateRow(
    double relative_time_seconds,
    const core::StateSnapshot& state,
    const std::array<double, 3>& body_euler,
    std::optional<std::size_t> point_count,
    std::string& output) {
  output.clear();
  output.reserve(kStateRowCapacity);
  appendDouble(
      output,
      relative_time_seconds,
      std::chars_format::general,
      6,
      20U);
  output.push_back(' ');
  appendVector(output, body_euler, std::chars_format::general, 6);
  output.push_back(' ');
  appendVector(output, state.position, std::chars_format::general, 6);
  output.push_back(' ');
  appendVector(
      output,
      eulerDegrees(state.extrinsic_orientation_quaternion),
      std::chars_format::general,
      6);
  output.push_back(' ');
  appendVector(
      output, state.extrinsic_translation, std::chars_format::general, 6);
  output.push_back(' ');
  appendVector(output, state.velocity, std::chars_format::general, 6);
  output.push_back(' ');
  appendVector(output, state.gyroscope_bias, std::chars_format::general, 6);
  output.push_back(' ');
  appendVector(
      output, state.accelerometer_bias, std::chars_format::general, 6);
  output.push_back(' ');
  appendVector(output, state.gravity, std::chars_format::general, 6);
  if (point_count) {
    output.push_back(' ');
    appendSize(output, *point_count);
  }
  output.push_back('\n');
}

// Formats one SO3 position/state row without retaining history.
void formatPositionRow(
    double relative_time_seconds,
    const core::StateSnapshot& state,
    std::string& output) {
  const Eigen::AngleAxisd angle_axis(rotationMatrix(state.rotation));
  const Eigen::Vector3d rotation_log =
      angle_axis.angle() * angle_axis.axis();
  output.clear();
  output.reserve(kPositionRowCapacity);
  appendDouble(
      output, relative_time_seconds, std::chars_format::fixed, 6);
  output.push_back(' ');
  appendDouble(output, rotation_log.x(), std::chars_format::fixed, 6);
  output.push_back(' ');
  appendDouble(output, rotation_log.y(), std::chars_format::fixed, 6);
  output.push_back(' ');
  appendDouble(output, rotation_log.z(), std::chars_format::fixed, 6);
  output.push_back(' ');
  appendVector(output, state.position, std::chars_format::fixed, 6);
  output.append(" 0.000000 0.000000 0.000000 ");
  appendVector(output, state.velocity, std::chars_format::fixed, 6);
  output.append(" 0.000000 0.000000 0.000000 ");
  appendVector(output, state.gyroscope_bias, std::chars_format::fixed, 6);
  output.push_back(' ');
  appendVector(output, state.accelerometer_bias, std::chars_format::fixed, 6);
  output.push_back(' ');
  appendVector(output, state.gravity, std::chars_format::fixed, 6);
  output.append("\r\n");
}

// Returns the exact streaming timing CSV header.
std::string timingHeader() {
  return "time_stamp, total time, scan point size, incremental time, "
      "search time, delete size, delete time, tree size st, tree size end, "
      "add point size, preprocess time\n";
}

// Formats one timing CSV value row in frozen column order.
void formatTimingRow(
    const core::FrameResult& result,
    std::string& output) {
  output.clear();
  output.reserve(kTimingRowCapacity);
  appendDouble(
      output,
      result.lidar_begin_time_seconds,
      std::chars_format::fixed,
      8);
  output.push_back(',');
  appendDouble(
      output, result.timings.total_seconds, std::chars_format::fixed, 8);
  output.push_back(',');
  appendSize(output, result.statistics.undistorted_point_count);
  output.push_back(',');
  appendDouble(
      output,
      result.timings.map_incremental_seconds,
      std::chars_format::fixed,
      8);
  output.append(",0.00000000,");
  appendSize(output, result.statistics.deleted_point_count);
  output.push_back(',');
  appendDouble(
      output,
      result.timings.map_delete_seconds,
      std::chars_format::fixed,
      8);
  output.push_back(',');
  appendSize(
      output, result.statistics.map_total_point_count_before_update);
  output.push_back(',');
  appendSize(output, result.statistics.map_total_point_count);
  output.push_back(',');
  appendSize(output, result.statistics.inserted_point_count);
  output.push_back(',');
  appendDouble(
      output,
      result.timings.preprocessing_seconds,
      std::chars_format::fixed,
      8);
  output.push_back('\n');
}

}  // namespace detail
}  // namespace ros2
}  // namespace fast_lio
