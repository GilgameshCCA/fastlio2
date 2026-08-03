#include "runtime_output.hpp"

#include <cstdlib>
#include <filesystem>
#include <optional>
#include <string>
#include <system_error>
#include <utility>

#include <geometry_msgs/msg/pose_stamped.hpp>

#include "result_adapter.hpp"
#include "runtime_output_internal.hpp"

namespace fast_lio {
namespace ros2 {
namespace {

// Returns one frozen result-sink bit in the eleven-bit mask.
constexpr std::uint16_t sinkBit(std::size_t index) {
  return static_cast<std::uint16_t>(1U << index);
}

// Opens one mandatory file and preserves the first open failure.
template <typename ImplType>
bool openRequiredFile(
    ImplType& impl,
    const std::filesystem::path& path,
    RuntimeFileMode mode,
    std::unique_ptr<RuntimeFile>& destination) {
  destination = impl.files->open(path, mode);
  return destination != nullptr;
}

// Returns ROS_HOME without exposing a mutable environment pointer.
std::optional<std::string> currentRosHome() {
  const char* value = std::getenv("ROS_HOME");
  if (value == nullptr || *value == '\0') {
    return std::nullopt;
  }
  return std::string(value);
}

}  // namespace

// Resolves the frozen configured/ROS_HOME/current-working root precedence.
std::filesystem::path resolveRuntimeOutputRoot(
    const std::string& configured,
    const std::optional<std::string>& ros_home,
    const std::filesystem::path& current_working_directory) {
  std::filesystem::path root;
  if (!configured.empty()) {
    root = configured;
    if (root.is_relative()) {
      root = current_working_directory / root;
    }
  } else if (ros_home && !ros_home->empty()) {
    root = std::filesystem::path(*ros_home) / "fast_lio";
  } else {
    root = current_working_directory / "fast_lio";
  }
  return std::filesystem::absolute(root).lexically_normal();
}

// Creates directories/files or returns null with the first exact failure.
std::unique_ptr<RuntimeOutput> RuntimeOutput::create(
    RuntimeOutputOptions options,
    std::shared_ptr<RuntimeFileFactory> files,
    RuntimeOutputStatus& status) noexcept {
  status = RuntimeOutputStatus::kInvalidConfiguration;
  if (!files || options.pcd_interval < 1 || options.pcd_interval > 100) {
    return nullptr;
  }

  try {
    const std::filesystem::path root = resolveRuntimeOutputRoot(
        options.output_directory,
        currentRosHome(),
        std::filesystem::current_path());
    auto impl = std::make_unique<Impl>(
        std::move(options), root, std::move(files));
    impl->path.header.frame_id = "camera_init";
    impl->path.header.stamp = impl->options.path_header_stamp;
    impl->prepared_path.header = impl->path.header;
    if (impl->options.path_enabled) {
      impl->path.poses.reserve(kMaximumPathPoses);
      impl->prepared_path.poses.reserve(kMaximumPathPoses);
    }
    if (impl->options.pcd_enabled) {
      impl->pcd_points.reserve(kMaximumPcdPoints);
    }

    std::error_code error;
    std::filesystem::create_directories(root / "Log", error);
    if (error) {
      status = RuntimeOutputStatus::kDirectoryCreateFailed;
      return nullptr;
    }
    std::filesystem::create_directories(root / "PCD", error);
    if (error) {
      status = RuntimeOutputStatus::kDirectoryCreateFailed;
      return nullptr;
    }

    const std::filesystem::path log = root / "Log";
    if (!openRequiredFile(
            *impl, log / "mat_pre.txt", RuntimeFileMode::kText,
            impl->pre_file) ||
        !openRequiredFile(
            *impl, log / "mat_out.txt", RuntimeFileMode::kText,
            impl->post_file) ||
        !openRequiredFile(
            *impl, log / "dbg.txt", RuntimeFileMode::kText,
            impl->debug_file)) {
      status = RuntimeOutputStatus::kFileOpenFailed;
      return nullptr;
    }
    if (impl->options.position_log_enabled) {
      if (!openRequiredFile(
              *impl, log / "pos_log.txt", RuntimeFileMode::kText,
              impl->position_file) ||
          !openRequiredFile(
              *impl, log / "fast_lio_time_log.csv",
              RuntimeFileMode::kText, impl->timing_file)) {
        status = RuntimeOutputStatus::kFileOpenFailed;
        return nullptr;
      }
      const std::string header = detail::timingHeader();
      if (!impl->timing_file->write(header.data(), header.size())) {
        status = RuntimeOutputStatus::kFileWriteFailed;
        return nullptr;
      }
    }

    status = RuntimeOutputStatus::kSuccess;
    return std::unique_ptr<RuntimeOutput>(
        new RuntimeOutput(std::move(impl)));
  } catch (...) {
    status = RuntimeOutputStatus::kPreparationFailed;
    return nullptr;
  }
}

// Takes the fully initialized hidden state after successful creation.
RuntimeOutput::RuntimeOutput(std::unique_ptr<Impl> impl) noexcept
    : impl_(std::move(impl)) {}

// Flushes nothing implicitly; lifecycle sinks own checked finalization.
RuntimeOutput::~RuntimeOutput() = default;

// Clears bounded session state after the prior segment has been flushed.
RuntimeOutputStatus RuntimeOutput::resetSession(
    std::uint64_t session_id) noexcept {
  if (session_id == 0U || impl_->session_active || impl_->pcd_frames != 0U) {
    return RuntimeOutputStatus::kInvalidSession;
  }
  impl_->active_session_id = session_id;
  impl_->session_active = true;
  impl_->session_retained = 0;
  impl_->session_average_total = 0.0;
  impl_->previous_post_euler = {};
  impl_->path.poses.clear();
  impl_->prepared_path.poses.clear();
  impl_->pcd_points.clear();
  impl_->pcd_frames = 0;
  impl_->pcd_segment_index = 1;
  impl_->prepared = {};
  impl_->prepared_valid = false;
  return RuntimeOutputStatus::kSuccess;
}

// Marks the matching session closed without discarding pending PCD data.
RuntimeOutputStatus RuntimeOutput::closeSession(
    std::uint64_t session_id) noexcept {
  if (!impl_->session_active || impl_->active_session_id != session_id ||
      impl_->pcd_frames != 0U) {
    return RuntimeOutputStatus::kInvalidSession;
  }
  impl_->session_active = false;
  impl_->prepared_valid = false;
  return RuntimeOutputStatus::kSuccess;
}

// Freezes gates, rows, and a candidate Path without an external side effect.
RuntimeOutputStatus RuntimeOutput::prepareResult(
    const core::FrameResult& result,
    const FrameMessages& messages,
    std::uint64_t delivery_sequence) noexcept {
  if (!impl_->session_active || result.session_id != impl_->active_session_id ||
      delivery_sequence == 0U ||
      (impl_->last_delivery_sequence &&
       delivery_sequence <= *impl_->last_delivery_sequence)) {
    return RuntimeOutputStatus::kInvalidResult;
  }

  try {
    impl_->prepared = {};
    impl_->prepared.enabled_sink_mask =
        sinkBit(0) | sinkBit(1) | sinkBit(6) | sinkBit(10);
    if (impl_->options.scan_enabled) {
      impl_->prepared.enabled_sink_mask |= sinkBit(2);
    }
    if (impl_->options.scan_enabled && impl_->options.body_scan_enabled) {
      impl_->prepared.enabled_sink_mask |= sinkBit(3);
    }
    if (impl_->options.pcd_enabled) {
      impl_->prepared.enabled_sink_mask |= sinkBit(5);
    }
    if (impl_->options.position_log_enabled) {
      impl_->prepared.enabled_sink_mask |=
          sinkBit(7) | sinkBit(8) | sinkBit(9);
    }

    const std::uint64_t retained_index = impl_->session_retained + 1U;
    if (impl_->options.path_enabled && retained_index % 10U == 0U) {
      impl_->prepared.enabled_sink_mask |= sinkBit(4);
      impl_->prepared_path = impl_->path;
      geometry_msgs::msg::PoseStamped pose;
      pose.header = messages.odometry.header;
      pose.pose = messages.odometry.pose.pose;
      if (impl_->prepared_path.poses.size() == kMaximumPathPoses) {
        impl_->prepared_path.poses.erase(
            impl_->prepared_path.poses.begin());
      }
      impl_->prepared_path.poses.push_back(std::move(pose));
      impl_->prepared.path = &impl_->prepared_path;
    }

    impl_->prepared_post_euler = detail::eulerDegrees(
        result.post_update_state.orientation_quaternion);
    detail::formatStateRow(
        result.session_relative_lidar_begin_time_seconds,
        result.pre_update_state,
        impl_->previous_post_euler,
        std::nullopt,
        impl_->prepared_pre_row);
    if (impl_->options.position_log_enabled) {
      detail::formatStateRow(
          result.session_relative_lidar_begin_time_seconds,
          result.post_update_state,
          impl_->prepared_post_euler,
          result.statistics.undistorted_point_count,
          impl_->prepared_post_row);
      detail::formatPositionRow(
          result.session_relative_lidar_begin_time_seconds,
          result.post_update_state,
          impl_->prepared_position_row);
      detail::formatTimingRow(result, impl_->prepared_timing_row);
    } else {
      impl_->prepared_post_row.clear();
      impl_->prepared_position_row.clear();
      impl_->prepared_timing_row.clear();
    }
    impl_->prepared_session_id = result.session_id;
    impl_->prepared_delivery_sequence = delivery_sequence;
    impl_->prepared_total_seconds = result.timings.total_seconds;
    impl_->prepared_valid = true;
    impl_->retained_committed = false;
    impl_->path_committed = false;
    impl_->pre_written = false;
    impl_->post_written = false;
    impl_->position_written = false;
    impl_->timing_written = false;
    return RuntimeOutputStatus::kSuccess;
  } catch (...) {
    impl_->prepared_valid = false;
    return RuntimeOutputStatus::kPreparationFailed;
  }
}

// Returns the current prepared gates and Path until the next preparation.
const RuntimePreparedResult& RuntimeOutput::preparedResult() const noexcept {
  return impl_->prepared;
}

// Advances retained clocks/averages after successful odometry publication.
RuntimeOutputStatus RuntimeOutput::commitRetainedResult() noexcept {
  if (!impl_->prepared_valid || impl_->retained_committed ||
      !impl_->session_active ||
      impl_->prepared_session_id != impl_->active_session_id) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  impl_->last_delivery_sequence = impl_->prepared_delivery_sequence;
  ++impl_->process_retained;
  ++impl_->session_retained;
  const double count = static_cast<double>(impl_->session_retained);
  impl_->session_average_total +=
      (impl_->prepared_total_seconds - impl_->session_average_total) / count;
  impl_->previous_post_euler = impl_->prepared_post_euler;
  impl_->retained_committed = true;
  return RuntimeOutputStatus::kSuccess;
}

// Commits the already published bounded Path candidate.
RuntimeOutputStatus RuntimeOutput::commitPath() noexcept {
  if (!impl_->prepared_valid || !impl_->retained_committed ||
      impl_->path_committed || !impl_->prepared.path) {
    return RuntimeOutputStatus::kInvalidResult;
  }
  try {
    impl_->path = impl_->prepared_path;
  } catch (...) {
    return RuntimeOutputStatus::kPreparationFailed;
  }
  impl_->path_committed = true;
  return RuntimeOutputStatus::kSuccess;
}

// Copies bounded counters without exposing mutable module state.
RuntimeOutputSnapshot RuntimeOutput::snapshot() const noexcept {
  return {
      impl_->process_retained,
      impl_->session_retained,
      impl_->last_delivery_sequence,
      impl_->path.poses.size(),
      impl_->path.poses.capacity(),
      impl_->prepared_path.poses.capacity(),
      impl_->pcd_frames,
      impl_->pcd_points.size(),
      impl_->pcd_written_segments,
      impl_->pre_rows,
      impl_->post_rows,
      impl_->position_rows,
      impl_->timing_rows,
      impl_->session_average_total,
      impl_->session_active};
}

}  // namespace ros2
}  // namespace fast_lio
