#ifndef FAST_LIO_ROS2_RUNTIME_OUTPUT_INTERNAL_HPP
#define FAST_LIO_ROS2_RUNTIME_OUTPUT_INTERNAL_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "runtime_output.hpp"

namespace fast_lio {
namespace ros2 {
namespace detail {

/** Pure row formatting helpers shared by the serial file sinks. */

// Returns legacy degree Euler angles from raw x/y/z/w coefficients.
std::array<double, 3> eulerDegrees(
    const std::array<double, 4>& quaternion);

// Formats one pre/post state row into a caller-owned reusable buffer.
void formatStateRow(
    double relative_time_seconds,
    const core::StateSnapshot& state,
    const std::array<double, 3>& body_euler,
    std::optional<std::size_t> point_count,
    std::string& output);

// Formats one SO3 position/state row into a caller-owned reusable buffer.
void formatPositionRow(
    double relative_time_seconds,
    const core::StateSnapshot& state,
    std::string& output);

// Returns the exact streaming timing CSV header.
std::string timingHeader();

// Formats one timing CSV value row into a caller-owned reusable buffer.
void formatTimingRow(
    const core::FrameResult& result,
    std::string& output);

}  // namespace detail

/** Hidden mutable state exclusively owned by the one output consumer. */
class RuntimeOutput::Impl {
 public:
  // Retains immutable policy and the injected serial file boundary.
  Impl(
      RuntimeOutputOptions value,
      std::filesystem::path root_value,
      std::shared_ptr<RuntimeFileFactory> file_factory)
      : options(std::move(value)),
        root(std::move(root_value)),
        files(std::move(file_factory)) {}

  RuntimeOutputOptions options;
  std::filesystem::path root;
  std::shared_ptr<RuntimeFileFactory> files;
  std::unique_ptr<RuntimeFile> pre_file;
  std::unique_ptr<RuntimeFile> post_file;
  std::unique_ptr<RuntimeFile> debug_file;
  std::unique_ptr<RuntimeFile> position_file;
  std::unique_ptr<RuntimeFile> timing_file;

  RuntimePreparedResult prepared;
  std::string prepared_pre_row;
  std::string prepared_post_row;
  std::string prepared_position_row;
  std::string prepared_timing_row;
  std::array<double, 3> prepared_post_euler{};
  std::uint64_t prepared_session_id = 0;
  std::uint64_t prepared_delivery_sequence = 0;
  double prepared_total_seconds = 0.0;
  bool prepared_valid = false;
  bool retained_committed = false;
  bool path_committed = false;
  bool pre_written = false;
  bool post_written = false;
  bool position_written = false;
  bool timing_written = false;

  nav_msgs::msg::Path path;
  nav_msgs::msg::Path prepared_path;
  std::vector<core::PointCloudView::Point> pcd_points;
  std::string pcd_header;
  std::size_t pcd_frames = 0;
  std::uint64_t pcd_segment_index = 1;
  std::uint64_t pcd_written_segments = 0;

  std::uint64_t active_session_id = 0;
  std::uint64_t process_retained = 0;
  std::uint64_t session_retained = 0;
  std::optional<std::uint64_t> last_delivery_sequence;
  std::array<double, 3> previous_post_euler{};
  double session_average_total = 0.0;
  std::uint64_t pre_rows = 0;
  std::uint64_t post_rows = 0;
  std::uint64_t position_rows = 0;
  std::uint64_t timing_rows = 0;
  bool session_active = false;
};

}  // namespace ros2
}  // namespace fast_lio

#endif  // FAST_LIO_ROS2_RUNTIME_OUTPUT_INTERNAL_HPP
